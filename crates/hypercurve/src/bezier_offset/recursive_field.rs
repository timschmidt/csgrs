//! Recursive quadratic-field towers: projective and monotone parameters, circle-target and chord-parallel systems for nested square-root offset carriers.

use super::*;

/// Consume an optional gcd or selected-root sign proof. A geometric decline
/// permits the next proof. A resource refusal retains its cause, including
/// when the ordered-field authority reported it without a shared work charge.
fn optional_ordered_field_proof<T>(
    proof: Result<Option<T>, RecursiveQuadraticOrderedFieldError<CurveError>>,
) -> CurveResult<Classification<Option<T>>> {
    match proof {
        Ok(result) => Ok(crate::policy::decided_after_work(result)),
        Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason)) => Ok(
            crate::policy::optional_specialization(Classification::Uncertain(reason)),
        ),
        Err(RecursiveQuadraticOrderedFieldError::Context(error)) => Err(error),
    }
}

/// A storage refusal from an ordered-field callback can arrive with no work
/// meter installed. Only an ordinary undecided coefficient permits fallback.
#[cfg(test)]
#[test]
fn recursive_polynomial_optional_proofs_preserve_the_reported_reason() {
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        assert_eq!(
            optional_ordered_field_proof::<bool>(Err(
                RecursiveQuadraticOrderedFieldError::Uncertain(reason)
            ))
            .unwrap(),
            Classification::Uncertain(reason)
        );
    }
    assert_eq!(
        optional_ordered_field_proof::<bool>(Err(RecursiveQuadraticOrderedFieldError::Uncertain(
            UncertaintyReason::RealSign
        )))
        .unwrap(),
        Classification::Decided(None)
    );
    assert_eq!(
        optional_ordered_field_proof(Ok(Some(false))).unwrap(),
        Classification::Decided(Some(false))
    );
}

impl BezierRecursiveCircleFrame2 {
    /// Imports a center and radial anchor together, retaining their shared
    /// source roots and positive generators before publishing the frame.
    pub(super) fn from_point_evidence(
        center: &CurvePoint2,
        support_center: &CurvePoint2,
        normal_denominator: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        let points = match recursive_projective_evidence_points(&[center, support_center], policy)?
        {
            Classification::Decided(Some(points)) => points,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let [center, support_center]: [BezierRecursiveQuadraticProjectivePoint2; 2] = points
            .try_into()
            .expect("a circle frame retains its center and radial anchor");
        let center = decided!(positive_recursive_projective_point(center)?, Ok);
        let support_center = decided!(positive_recursive_projective_point(support_center)?, Ok);
        Ok(Classification::Decided(Some(Self {
            field: center.denominator.field(),
            center,
            support_center,
            normal_denominator,
        })))
    }

    /// Lift both projective points into the requested field while preserving the scalar used to
    /// normalize their common radial. An incompatible field gives `Unsupported`. Preserve work and storage refusals.
    pub(super) fn lifted_to(
        &self,
        field: &RecursiveQuadraticField,
    ) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            field: field.clone(),
            center: self.center.lifted_to(field)?,
            support_center: self.support_center.lifted_to(field)?,
            normal_denominator: self.normal_denominator.clone(),
        })
    }
}

impl BezierRecursiveCircleTargetSystem2 {
    /// Return the sum of the two coefficient polynomials for unit speed, or their squared
    /// magnitude difference for radical elimination. Roots of the latter require sheet replay.
    pub(super) fn expression_polynomial(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
    ) -> Result<Vec<RecursiveQuadraticValue>, UncertaintyReason> {
        if self.unit_target_speed {
            recursive_quadratic_polynomial_combine(&expression.rational, &expression.radical, false)
        } else {
            expression.squared_magnitude_difference().map(<[_]>::to_vec)
        }
    }

    /// Project the recursive coefficients to a dense polynomial and require its selected base
    /// roots and both base radicands to agree with this system.
    pub(super) fn projected_polynomial(
        &self,
        coefficients: &[RecursiveQuadraticValue],
    ) -> Result<DenseTensorPolynomial, UncertaintyReason> {
        let (base, projection) = recursive_quadratic_polynomial_projection(coefficients)?;
        (Arc::ptr_eq(&base, &self.base) || recursive_quadratic_bases_equivalent(&base, &self.base))
            .then_some(projection)
            .ok_or(UncertaintyReason::Unsupported)
    }

    /// Form the speed-eliminated polynomial and project its coefficient tower. An incompatible
    /// base gives `Unsupported`. Preserve the first arithmetic or projection failure.
    pub(super) fn expression_projection(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
    ) -> Result<DenseTensorPolynomial, UncertaintyReason> {
        let coefficients = self.expression_polynomial(expression)?;
        self.projected_polynomial(&coefficients)
    }

    /// Form denominator times the diameter expression minus radial coefficient times its
    /// homogeneous scale, sharing the original speed radicand.
    pub(super) fn diameter_parameter_expression(
        &self,
        denominator: &Real,
        radial_coefficient: &Real,
    ) -> Result<BezierRecursiveQuadraticParallelExpression2, UncertaintyReason> {
        let combine = |diameter: &[RecursiveQuadraticValue], radius: &[RecursiveQuadraticValue]| {
            let diameter = recursive_quadratic_polynomial_scale_real(diameter, denominator)?;
            let radius = recursive_quadratic_polynomial_scale_real(radius, radial_coefficient)?;
            recursive_quadratic_polynomial_combine(&diameter, &radius, true)
        };
        Ok(BezierRecursiveQuadraticParallelExpression2::new(
            combine(
                &self.diameter.rational,
                &self.radius_squared_denominator.rational,
            )?,
            combine(
                &self.diameter.radical,
                &self.radius_squared_denominator.radical,
            )?,
            self.circle.speed_squared.clone(),
        ))
    }

    /// Project the cleared diameter-coordinate comparison for candidate enumeration.
    pub(super) fn diameter_parameter_projection(
        &self,
        denominator: &Real,
        radial_coefficient: &Real,
    ) -> Result<DenseTensorPolynomial, UncertaintyReason> {
        self.expression_projection(
            &self.diameter_parameter_expression(denominator, radial_coefficient)?,
        )
    }

    /// Test whether an isolated projection candidate satisfies the chosen speed sheet by
    /// enclosing the original expression. Overlapping bounds may leave the test undecided.
    pub(super) fn expression_root_by_interval(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
        target_parameter: &BezierParameter2,
    ) -> CurveResult<Option<bool>> {
        recursive_quadratic_parallel_expression_root_by_interval(
            expression,
            self.unit_target_speed,
            target_parameter,
        )
    }

    /// Bound the unsquared expression on successively refined boxes around a native target
    /// parameter. Return a sign only when the bounds certify it.
    pub(super) fn expression_interval_sign(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
        target_parameter: &BezierParameter2,
    ) -> CurveResult<Option<RealSign>> {
        recursive_quadratic_parameter_interval_sign(
            target_parameter,
            |target, source_steps, coefficient_precision| {
                recursive_quadratic_parallel_expression_interval(
                    expression,
                    self.unit_target_speed,
                    target,
                    source_steps,
                    coefficient_precision,
                )
            },
        )
    }

    /// Enclose a speed-independent polynomial on the selected target box and refine the
    /// coefficient bounds with it.
    pub(super) fn polynomial_interval_sign(
        &self,
        polynomial: &[RecursiveQuadraticValue],
        target_parameter: &BezierParameter2,
    ) -> CurveResult<Option<RealSign>> {
        recursive_quadratic_parameter_interval_sign(
            target_parameter,
            |target, source_steps, coefficient_precision| {
                recursive_quadratic_polynomial_interval(
                    polynomial,
                    target,
                    source_steps,
                    coefficient_precision,
                )
            },
        )
    }

    /// Returns `Some(None)` for a certified point on the excluded half,
    /// `Some(Some(location))` for a certified retained location, and `None`
    /// when exact recursive-field replay remains necessary. A failed
    /// target reservation blocks both interval and field replay.
    pub(super) fn contact_location_by_interval(
        &self,
        target_parameter: &BezierParameter2,
    ) -> CurveResult<Option<Option<BezierAlgebraicCuspSemicircleContactLocation2>>> {
        use BezierAlgebraicCuspSemicircleContactLocation2 as Location;
        Ok(
            match self.expression_interval_sign(&self.selected_half_plane, target_parameter)? {
                None => None,
                Some(RealSign::Negative) => Some(None),
                Some(RealSign::Positive) => Some(Some(Location::Interior)),
                Some(RealSign::Zero) => {
                    match self.expression_interval_sign(&self.diameter, target_parameter)? {
                        Some(RealSign::Positive) => Some(Some(Location::Start)),
                        Some(RealSign::Negative) => Some(Some(Location::End)),
                        Some(RealSign::Zero) | None => None,
                    }
                }
            },
        )
    }

    /// Embed this native candidate and prepare its guarded speed for repeated circle
    /// predicates. A zero denominator or required speed rejects the parameter.
    pub(super) fn candidate_evaluation(
        &self,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveQuadraticParallelEvaluation2>>> {
        recursive_quadratic_parallel_candidate_evaluation(
            &self.field,
            &self.base,
            &self.weight,
            &self.circle.speed_squared,
            self.unit_target_speed,
            target_parameter,
            policy,
        )
    }

    /// Use the already-selected target parameter and speed to sign the unsquared expression
    /// under the supplied policy.
    pub(super) fn expression_sign_with_evaluation(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let value = decided!(
            optional_recursive_image(evaluation.expression_value(expression)),
            Ok
        )
        .ok_or_else(|| {
            CurveError::Topology(
                "a recursive circle/parallel expression exceeded its field budget".into(),
            )
        })?;
        value.sign(policy)
    }

    /// Build the target evaluation and sign the expression. An excluded parameter yields
    /// boundary uncertainty.
    pub(super) fn expression_sign_at_parameter(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let evaluation = match self.candidate_evaluation(target_parameter, policy)? {
            Classification::Decided(Some(evaluation)) => evaluation,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        self.expression_sign_with_evaluation(expression, &evaluation, policy)
    }

    /// Evaluate the coefficients in the target field and classify the resulting scalar. Field
    /// arithmetic failure returns a topology error.
    pub(super) fn polynomial_sign_with_evaluation(
        &self,
        polynomial: &[RecursiveQuadraticValue],
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let value = decided!(
            optional_recursive_image(evaluation.polynomial_value(polynomial)),
            Ok
        )
        .ok_or_else(|| {
            CurveError::Topology(
                "a recursive circle/parallel polynomial exceeded its field budget".into(),
            )
        })?;
        value.sign(policy)
    }

    /// Check the weight on a recursive parameter before signing the polynomial there. Native
    /// Bézier parameters use the guarded target evaluation. Other representations are
    /// unsupported.
    pub(super) fn polynomial_sign_at_region_parameter(
        &self,
        polynomial: &[RecursiveQuadraticValue],
        target_parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        if target_parameter.as_recursive_projective().is_some() {
            match policy.strict_predicate_pass(|| {
                recursive_projective_polynomial_sign_at_parameter(
                    &self.field,
                    &self.weight,
                    target_parameter,
                    policy,
                )
            })? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            return recursive_projective_polynomial_sign_at_parameter(
                &self.field,
                polynomial,
                target_parameter,
                policy,
            );
        }
        let Some(parameter) = target_parameter.as_bezier_parameter() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let evaluation = match self.candidate_evaluation(parameter, policy)? {
            Classification::Decided(Some(evaluation)) => evaluation,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        self.polynomial_sign_with_evaluation(polynomial, &evaluation, policy)
    }

    /// Use a single polynomial for unit speed. For a normal parallel, evaluate at a native
    /// parameter or determine the positive-root expression sign from component signs.
    pub(super) fn expression_sign_at_region_parameter(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
        target_parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        if self.unit_target_speed {
            let polynomial = decided!(
                Classification::from(self.expression_polynomial(expression)),
                Ok
            );
            return self.polynomial_sign_at_region_parameter(&polynomial, target_parameter, policy);
        }
        if let Some(parameter) = target_parameter.as_bezier_parameter() {
            return self.expression_sign_at_parameter(expression, parameter, policy);
        }
        expression.sign_with_positive_speed(policy, |polynomial| {
            self.polynomial_sign_at_region_parameter(polynomial, target_parameter, policy)
        })
    }

    /// Assuming circle incidence, classify a region parameter against the selected half-plane.
    /// On the diameter a strict radial sign names the endpoint. Two zero signs are
    /// inconsistent.
    pub(super) fn contact_location_at_region_parameter(
        &self,
        target_parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleContactLocation2>>> {
        let selected = decided!(
            self.expression_sign_at_region_parameter(
                &self.selected_half_plane,
                target_parameter,
                policy,
            )?,
            Ok
        );
        Ok(match selected {
            RealSign::Negative => Classification::Decided(None),
            RealSign::Positive => Classification::Decided(Some(
                BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            )),
            RealSign::Zero => match self.expression_sign_at_region_parameter(
                &self.diameter,
                target_parameter,
                policy,
            )? {
                Classification::Decided(RealSign::Positive) => Classification::Decided(Some(
                    BezierAlgebraicCuspSemicircleContactLocation2::Start,
                )),
                Classification::Decided(RealSign::Negative) => Classification::Decided(Some(
                    BezierAlgebraicCuspSemicircleContactLocation2::End,
                )),
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::Topology(
                        "a recursive circle/rational contact had zero diameter side".into(),
                    ));
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        })
    }

    /// Isolate last-axis roots of the supplied projection on its selected base and requested
    /// domain under strict predicates.
    pub(super) fn expression_parameters(
        &self,
        polynomial: &DenseTensorPolynomial,
        domain: SelectedThirdAxisDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        policy.strict_predicate_pass(|| {
            selected_dense_last_axis_parameters(polynomial, self.base.sources(), domain, policy)
        })
    }

    /// Replay discrete projected candidates against the original expression under strict
    /// predicates. Preserve non-discrete projection outcomes and typed uncertainty.
    pub(super) fn retained_expression_parameters(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
        domain: SelectedThirdAxisDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        let projection = decided!(
            Classification::from(self.expression_projection(expression)),
            Ok
        );
        let candidates = match self.expression_parameters(&projection, domain, policy)? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
                candidates
            }
            Classification::Decided(projection) => {
                return Ok(Classification::Decided(projection));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let mut retained = Vec::with_capacity(candidates.len());
        for candidate in candidates {
            match policy.strict_predicate_pass(|| {
                self.expression_sign_at_parameter(expression, &candidate, policy)
            })? {
                Classification::Decided(RealSign::Zero) => retained.push(candidate),
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(Classification::Decided(
            BezierAlgebraicFiberProjection2::Parameters(retained),
        ))
    }

    /// Enumerate projected roots with the target span’s finite interval and declared incident
    /// extension domain.
    pub(super) fn parameters_with_incident_domain(
        &self,
        polynomial: &DenseTensorPolynomial,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        policy.strict_predicate_pass(|| {
            selected_dense_last_axis_parameters_with_incident_domain(
                polynomial,
                self.base.sources(),
                domain,
                policy,
            )
        })
    }

    /// Prefer the retained pair specialization. Otherwise specialize the stored incidence
    /// projection once at its base roots and query that univariate on the requested domain.
    pub(super) fn incidence_parameters_with_incident_domain(
        &self,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        if let Some(fast_path) = self.direct_pair_fast_path.as_ref() {
            return fast_path.parameters_with_incident_domain(domain, policy);
        }
        let Some(projection) = self.projection.as_ref() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        policy.strict_predicate_pass(|| {
            let univariate = if let Some(univariate) = self.incidence_univariate.get() {
                univariate
            } else {
                let univariate = decided!(
                    selected_dense_last_axis_univariate(projection, self.base.sources(), policy,)?,
                    Ok
                );
                let _ = self.incidence_univariate.set(univariate);
                self.incidence_univariate
                    .get()
                    .expect("a selected-fiber univariate was just retained")
            };
            selected_dense_last_axis_univariate_parameters_with_incident_domain(
                univariate, domain, policy,
            )
        })
    }

    /// Use an already embedded circle contact to test half-plane membership and distinguish the
    /// two diameter endpoints. An excluded half gives an empty location.
    pub(super) fn contact_location_with_evaluation(
        &self,
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleContactLocation2>>> {
        let selected = decided!(
            self.expression_sign_with_evaluation(&self.selected_half_plane, evaluation, policy,)?,
            Ok
        );
        Ok(match selected {
            RealSign::Negative => Classification::Decided(None),
            RealSign::Positive => Classification::Decided(Some(
                BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            )),
            RealSign::Zero => {
                match self.expression_sign_with_evaluation(&self.diameter, evaluation, policy)? {
                    Classification::Decided(RealSign::Positive) => Classification::Decided(Some(
                        BezierAlgebraicCuspSemicircleContactLocation2::Start,
                    )),
                    Classification::Decided(RealSign::Negative) => Classification::Decided(Some(
                        BezierAlgebraicCuspSemicircleContactLocation2::End,
                    )),
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "a recursive circle/parallel contact had zero diameter side".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                }
            }
        })
    }

    /// Combine the scaled tangent cross and dot predicates after putting both over the same
    /// positive target-speed factor.
    pub(super) fn tangent_cross_dot_source_expression(
        &self,
        cross_scale: &Real,
        dot_scale: &Real,
    ) -> Result<BezierRecursiveQuadraticParallelExpression2, UncertaintyReason> {
        // The stored dot expression includes one positive target-speed
        // factor. Apply that same factor to cross before combining them.
        Ok(BezierRecursiveQuadraticParallelExpression2::new(
            recursive_quadratic_polynomial_scale_real(
                &self.tangent_dot_source.rational,
                dot_scale,
            )?,
            recursive_quadratic_polynomial_combine(
                &recursive_quadratic_polynomial_scale_real(
                    &self.tangent_cross_source,
                    cross_scale,
                )?,
                &recursive_quadratic_polynomial_scale_real(
                    &self.tangent_dot_source.radical,
                    dot_scale,
                )?,
                false,
            )?,
            self.circle.speed_squared.clone(),
        ))
    }

    /// Sign the scaled tangent relation using the direct pair when applicable, then interval
    /// evidence and finally replay in the region parameter’s chart. A resource
    /// refusal stops the search even when a later interval could separate zero.
    pub(super) fn tangent_cross_dot_source_sign(
        &self,
        target_parameter: &CurveParameter2,
        cross_scale: &Real,
        dot_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(parameter) = target_parameter.as_bezier_parameter()
            && let Some(fast_path) = self.direct_pair_fast_path.as_ref()
            && let Some(sign) = decided!(
                crate::policy::optional_predicate(fast_path.tangent_cross_dot_source_sign(
                    parameter,
                    cross_scale,
                    dot_scale,
                    policy,
                )?),
                Ok
            )
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-circle-parallel-map-predicate",
                "direct-pair-tangent",
            );
            return Ok(Classification::Decided(sign));
        }
        let expression = decided!(
            Classification::from(self.tangent_cross_dot_source_expression(cross_scale, dot_scale)),
            Ok
        );
        if let Some(parameter) = target_parameter.as_bezier_parameter()
            && let Some(sign) = decided!(
                crate::policy::decided_after_work(
                    self.expression_interval_sign(&expression, parameter)?
                ),
                Ok
            )
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-circle-parallel-map-predicate",
                "recursive-tangent-interval",
            );
            return Ok(Classification::Decided(sign));
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-circle-parallel-map-predicate",
            "recursive-tangent",
        );
        self.expression_sign_at_region_parameter(&expression, target_parameter, policy)
            .map(crate::policy::classification_after_work)
    }

    /// Compare the target’s diameter coordinate with the supplied homogeneous radial value,
    /// trying direct-pair and interval proofs before recursive sign evaluation.
    /// Only an ordinary decline allows the next proof.
    pub(super) fn diameter_parameter_sign(
        &self,
        target_parameter: &CurveParameter2,
        denominator: &Real,
        radial_coefficient: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(parameter) = target_parameter.as_bezier_parameter()
            && let Some(fast_path) = self.direct_pair_fast_path.as_ref()
            && let Some(sign) = decided!(
                crate::policy::optional_predicate(fast_path.diameter_parameter_sign(
                    parameter,
                    denominator,
                    radial_coefficient,
                    policy,
                )?),
                Ok
            )
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-circle-parallel-map-predicate",
                "direct-pair-diameter",
            );
            return Ok(Classification::Decided(sign));
        }
        let expression = decided!(
            Classification::from(
                self.diameter_parameter_expression(denominator, radial_coefficient)
            ),
            Ok
        );
        if let Some(parameter) = target_parameter.as_bezier_parameter()
            && let Some(sign) = decided!(
                crate::policy::decided_after_work(
                    self.expression_interval_sign(&expression, parameter)?
                ),
                Ok
            )
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-circle-parallel-map-predicate",
                "recursive-diameter-interval",
            );
            return Ok(Classification::Decided(sign));
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-circle-parallel-map-predicate",
            "recursive-diameter",
        );
        self.expression_sign_at_region_parameter(&expression, target_parameter, policy)
            .map(crate::policy::classification_after_work)
    }
}

impl BezierRecursiveFixedDistanceSystem2 {
    /// Project coefficients and accept the resulting polynomial only when its selected base
    /// agrees with the center’s base.
    pub(super) fn projected_polynomial(
        &self,
        coefficients: &[RecursiveQuadraticValue],
    ) -> Result<DenseTensorPolynomial, UncertaintyReason> {
        let (base, projection) = recursive_quadratic_polynomial_projection(coefficients)?;
        recursive_quadratic_bases_equivalent(&base, &self.base)
            .then_some(projection)
            .ok_or(UncertaintyReason::Unsupported)
    }

    /// Isolate last-axis roots over the fixed center’s selected roots in the requested target
    /// domain under strict predicates.
    pub(super) fn parameters(
        &self,
        projection: &DenseTensorPolynomial,
        domain: SelectedThirdAxisDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        policy.strict_predicate_pass(|| {
            selected_dense_last_axis_parameters(projection, self.base.sources(), domain, policy)
        })
    }

    /// Prepare the isolated target parameter with its nonzero weight and the speed required by
    /// the fixed-distance equation.
    pub(super) fn candidate_evaluation(
        &self,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveQuadraticParallelEvaluation2>>> {
        recursive_quadratic_parallel_candidate_evaluation(
            &self.field,
            &self.base,
            &self.source_weight,
            &self.incidence.speed_squared,
            self.unit_target_speed,
            target_parameter,
            policy,
        )
    }

    /// Sign the original distance residual in the candidate’s selected speed field. This
    /// distinguishes conjugate roots of the projection.
    pub(super) fn expression_sign(
        &self,
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(
            optional_recursive_image(evaluation.expression_value(&self.incidence)),
            Ok
        )
        .ok_or_else(|| {
            CurveError::Topology(
                "a recursive fixed-distance replay exceeded its retained field budget".into(),
            )
        })?
        .sign(policy)
    }

    /// Replay the distance equation on an isolated candidate using certified intervals before
    /// adjoining a speed root.
    pub(super) fn expression_root_by_interval(
        &self,
        target_parameter: &BezierParameter2,
    ) -> CurveResult<Option<bool>> {
        recursive_quadratic_parallel_expression_root_by_interval(
            &self.incidence,
            self.unit_target_speed,
            target_parameter,
        )
    }
}

impl BezierRecursiveLineParameterIdentity2 {
    /// Recognize the same oriented line parameter for two contacts on a shared source frame.
    /// Require equal radial distances, matching traversal and strict equality of
    /// corresponding line endpoints. When exactly one identity carries a similarity, map the
    /// other line before comparing. An unproved comparison or two different stored
    /// similarities yields false.
    pub(super) fn same_parameterization(&self, other: &Self) -> bool {
        if !Arc::ptr_eq(&self.source_frame, &other.source_frame)
            || self.source_clockwise != other.source_clockwise
            || compare_reals(
                &self.source_radial_distance,
                &other.source_radial_distance,
                &CurveContext::STRICT,
            ) != Some(std::cmp::Ordering::Equal)
        {
            return false;
        }
        let same_point = |first: &Point2, second: &Point2| {
            compare_reals(first.x(), second.x(), &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Equal)
                && compare_reals(first.y(), second.y(), &CurveContext::STRICT)
                    == Some(std::cmp::Ordering::Equal)
        };
        let same_line = |first: &LineSeg2, second: &LineSeg2| {
            same_point(first.start(), second.start()) && same_point(first.end(), second.end())
        };
        let transformed_line = |source: &LineSeg2, transform: &Similarity2, target: &LineSeg2| {
            same_point(
                &source.start().transform_similarity(transform),
                target.start(),
            ) && same_point(&source.end().transform_similarity(transform), target.end())
        };
        match (&self.transform, &other.transform) {
            (None, None) => same_line(&self.line, &other.line),
            (Some(first), Some(second)) if first == second => same_line(&self.line, &other.line),
            (None, Some(transform)) => transformed_line(&self.line, transform, &other.line),
            (Some(transform), None) => transformed_line(&other.line, transform, &self.line),
            (Some(_), Some(_)) => false,
        }
    }
}

/// A scalar equals an endpoint or lies strictly between both. A local
/// crossing's defining sign determines order only on this certified interval.
fn in_selected_bracket(
    value_vs_lower: Option<std::cmp::Ordering>,
    upper_vs_value: Option<std::cmp::Ordering>,
) -> bool {
    use std::cmp::Ordering::{Equal, Greater};
    matches!(
        (value_vs_lower, upper_vs_value),
        (Some(Equal), _) | (_, Some(Equal)) | (Some(Greater), Some(Greater))
    )
}

impl BezierRecursiveMonotoneParameter2 {
    /// Decides whether a real polynomial vanishes at this mapped monotone
    /// root without bracketing it further.
    ///
    /// The source root is the unique zero of the authored incidence
    /// `f = a + b*sqrt(S)` in its bracket, and a root of `R = a^2 - b^2*S`
    /// over the retained field. A strict interval sign of the conjugate sheet
    /// `a - b*sqrt(S)` on the bracket proves `R` has no other root there, so
    /// the gcd of `R` and the query composed with the projective map decides
    /// vanishing exactly. Missing separation permits a fallback. Refusing
    /// the mapped coefficient row stops the proof with a storage error.
    pub(super) fn polynomial_vanishes(
        &self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<bool>>> {
        let Some(degree) = coefficients
            .iter()
            .rposition(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
        else {
            return Ok(crate::policy::decided_after_work(Some(true)));
        };
        let coefficients = &coefficients[..=degree];
        if let Some(source) = self.exact_source_value() {
            let mapped = self.map_value(source)?;
            return Ok(crate::policy::decided_after_work(
                real_sign(
                    &Real::eval_poly(coefficients, &mapped),
                    &policy.strict_counterpart(),
                )
                .map(|sign| sign == RealSign::Zero),
            ));
        }
        let Some(defining) = decided!(
            optional_recursive_image(self.system.incidence_polynomial()),
            Ok
        ) else {
            return Ok(crate::policy::decided_after_work(None));
        };
        let interval = RealInterval {
            lower: self.source_lower.clone(),
            upper: self.source_upper.clone(),
        };
        if !self
            .system
            .incidence
            .radical
            .iter()
            .all(RecursiveQuadraticValue::is_structurally_zero)
        {
            let mut conjugate_is_separated = false;
            for (steps, precision) in [(0_usize, -128_i32), (8, -256), (32, -512)] {
                if matches!(
                    decided!(
                        optional_enclosure(
                            self.system
                                .conjugate_incidence_interval_sign(&interval, steps, precision)
                        ),
                        Ok
                    ),
                    Some(RealSign::Positive | RealSign::Negative)
                ) {
                    conjugate_is_separated = true;
                    break;
                }
            }
            if !conjugate_is_separated {
                return Ok(crate::policy::decided_after_work(None));
            }
        }
        // Q(t) = d(t)^n P(n(t)/d(t)) for the projective map n/d.
        let numerator = [self.map_numerator[0].clone(), self.map_numerator[1].clone()];
        let denominator = [
            self.map_denominator[0].clone(),
            self.map_denominator[1].clone(),
        ];
        let mut composed = vec![Real::zero()];
        for (power, coefficient) in coefficients.iter().enumerate() {
            let term = polynomial_scale(
                &polynomial_multiply(
                    &polynomial_power(&numerator, power),
                    &polynomial_power(&denominator, degree - power),
                ),
                coefficient,
            );
            composed = polynomial_add(&composed, &term);
        }
        let query = decided!(
            recursive_quadratic_real_polynomial(&self.system.field, composed),
            Ok
        );
        let mut context = RecursiveQuadraticOrderedFieldContext {
            field: self.system.field.clone(),
            policy: *policy,
        };
        optional_ordered_field_proof(hypersolve::ordered_field_vanishes_at_selected_root(
            defining,
            &query,
            &hypersolve::IsolatedRootInterval {
                lower: interval.lower,
                upper: interval.upper,
                exact_root: None,
                distinct_root_count: 1,
            },
            &mut context,
        ))
    }

    /// Borrow the source point after bisection collapsed both bracket ends
    /// onto a certified zero of the incidence relation.
    pub(super) fn exact_source_value(&self) -> Option<&Real> {
        (self.source_lower_sign == RealSign::Zero && self.source_upper_sign == RealSign::Zero)
            .then_some(&self.source_lower)
    }

    /// Evaluate the retained numerator and denominator at a source parameter.
    /// Scalar division propagates its domain or nonzero-proof error.
    pub(super) fn map_value(&self, source: &Real) -> CurveResult<Real> {
        let numerator = &self.map_numerator[0] + &self.map_numerator[1] * source;
        let denominator = &self.map_denominator[0] + &self.map_denominator[1] * source;
        Ok((numerator / denominator)?)
    }

    /// Sign the Möbius determinant under strict policy. On the pole-free
    /// source bracket this also signs the derivative, whose denominator is squared.
    pub(super) fn map_derivative_sign(&self) -> Option<RealSign> {
        real_sign(
            &Real::diff_of_products(
                &self.map_numerator[1],
                &self.map_denominator[0],
                &self.map_numerator[0],
                &self.map_denominator[1],
            ),
            &CurveContext::STRICT,
        )
    }

    /// Map a collapsed source to a singleton or order both mapped bounds
    /// by the determinant sign. An unknown or zero sign on a proper bracket
    /// leaves the bounds unavailable.
    pub(super) fn mapped_bounds(&self) -> CurveResult<Option<(Real, Real)>> {
        let first = self.map_value(&self.source_lower)?;
        if self.exact_source_value().is_some() {
            return Ok(Some((first.clone(), first)));
        }
        let second = self.map_value(&self.source_upper)?;
        Ok(match self.map_derivative_sign() {
            Some(RealSign::Positive) => Some((first, second)),
            Some(RealSign::Negative) => Some((second, first)),
            Some(RealSign::Zero) | None => None,
        })
    }

    /// Share one coefficient enclosure across this contact and its mapped views.
    /// A concurrent preparation or an uninterrupted attempt with unavailable
    /// bounds leaves the exact midpoint sign as the fallback. A work or
    /// storage refusal clears the attempt flag without caching a decline,
    /// so a later scope can refine the same sources.
    pub(super) fn prepared_interval_system(
        &self,
    ) -> Classification<Option<Arc<BezierRecursiveProjectiveChordParallelIntervalSystem2>>> {
        /// Target refinement count for each selected source in the shared coefficient box.
        const SOURCE_REFINEMENT_STEPS: usize = 1664;
        /// Binary precision exponent used for enclosing coefficients over that box.
        const COEFFICIENT_PRECISION: i32 = -1920;

        decided!(crate::policy::decided_after_work(()));
        {
            let mut cache = self
                .refinement_cache
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if let Some(system) = cache.interval_system.as_ref() {
                return Classification::Decided(Some(Arc::clone(system)));
            }
            if cache.interval_system_attempted {
                return Classification::Decided(None);
            }
            cache.interval_system_attempted = true;
        }

        if std::env::var_os("HYPERCURVE_DEBUG_MONOTONE_INTERVAL").is_some() {
            eprintln!(
                "preparing monotone interval system at target step {}",
                self.source_refinement_steps
            );
        }
        let prepared = crate::policy::optional_predicate(
            self.system
                .prepare_incidence_interval_system(SOURCE_REFINEMENT_STEPS, COEFFICIENT_PRECISION),
        );
        if std::env::var_os("HYPERCURVE_DEBUG_MONOTONE_INTERVAL").is_some() {
            eprintln!(
                "prepared monotone interval system={}",
                matches!(prepared, Classification::Decided(Some(_)))
            );
        }
        let mut cache = self
            .refinement_cache
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let prepared = match crate::policy::classification_after_work(prepared) {
            Classification::Decided(system) => system,
            Classification::Uncertain(reason) => {
                cache.interval_system_attempted = false;
                return Classification::Uncertain(reason);
            }
        };
        cache.interval_system = prepared.map(Arc::new);
        Classification::Decided(cache.interval_system.clone())
    }

    /// Bisect a proper source bracket at the cost of one refinement unit plus
    /// any coefficient work. A certified midpoint zero collapses the bracket.
    /// An interrupted preparation or unresolved incidence leaves it untouched.
    pub(super) fn refine_once(&mut self, policy: &CurveContext) -> CurveResult<Classification<()>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if self.exact_source_value().is_some() {
            return Ok(Classification::Decided(()));
        }
        if hypersolve::work_budget::consume(hypersolve::work_budget::WorkKind::RootRefinement, 1)
            .is_err()
        {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let midpoint = ((&self.source_lower + &self.source_upper) / Real::from(2_i8))?;
        let interval_system = decided!(self.prepared_interval_system(), Ok);
        let target = interval_system
            .as_ref()
            .and_then(|system| system.parameter_interval(&midpoint))
            .unwrap_or_else(|| RealInterval {
                lower: midpoint.clone(),
                upper: midpoint.clone(),
            });
        let interval_sign = interval_system
            .as_ref()
            .and_then(|system| system.incidence_sign(&target));
        if std::env::var_os("HYPERCURVE_DEBUG_MONOTONE_INTERVAL").is_some()
            && interval_system.is_some()
            && interval_sign.is_none()
        {
            eprintln!(
                "prepared monotone interval declined target step {}",
                self.source_refinement_steps
            );
        }
        let sign = match interval_sign.map_or_else(
            || {
                policy
                    .strict_predicate_pass(|| self.system.incidence_sign_at_real(&midpoint, policy))
            },
            |sign| {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-monotone-refinement",
                    "prepared-incidence-interval",
                );
                Ok(Classification::Decided(sign))
            },
        )? {
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        match sign {
            RealSign::Zero => {
                self.source_lower = midpoint.clone();
                self.source_upper = midpoint;
                self.source_lower_sign = RealSign::Zero;
                self.source_upper_sign = RealSign::Zero;
            }
            sign if sign == self.source_lower_sign => {
                self.source_lower = midpoint;
            }
            sign if sign == self.source_upper_sign => {
                self.source_upper = midpoint;
            }
            _ => {
                return Err(CurveError::Topology(
                    "a monotone recursive root left its opposite-sign bracket".into(),
                ));
            }
        }
        self.source_refinement_steps = self
            .source_refinement_steps
            .checked_add(1)
            .ok_or_else(|| CurveError::Topology("monotone refinement depth overflow".into()))?;
        Ok(Classification::Decided(()))
    }

    /// Request additional steps relative to this view. Start from the deepest
    /// shared source bracket and publish only a completed, deeper refinement.
    /// A collapsed bracket satisfies any representable remaining depth.
    pub(super) fn refined_by(
        &self,
        steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let target_steps = self
            .source_refinement_steps
            .checked_add(steps)
            .ok_or_else(|| CurveError::Topology("monotone refinement depth overflow".into()))?;
        let cached = self
            .refinement_cache
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        let mut refined = self.clone();
        if cached.steps > refined.source_refinement_steps {
            refined.source_lower = cached.source_lower;
            refined.source_upper = cached.source_upper;
            refined.source_lower_sign = cached.source_lower_sign;
            refined.source_upper_sign = cached.source_upper_sign;
            refined.source_refinement_steps = cached.steps;
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-projective-monotone-refinement",
                "shared-bracket",
            );
        }
        while refined.source_refinement_steps < target_steps {
            if refined.exact_source_value().is_some() {
                refined.source_refinement_steps = target_steps;
                break;
            }
            match refined.refine_once(policy)? {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let mut cache = self
            .refinement_cache
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if refined.source_refinement_steps > cache.steps {
            cache.source_lower = refined.source_lower.clone();
            cache.source_upper = refined.source_upper.clone();
            cache.source_lower_sign = refined.source_lower_sign;
            cache.source_upper_sign = refined.source_upper_sign;
            cache.steps = refined.source_refinement_steps;
        }
        Ok(Classification::Decided(refined))
    }

    /// Compare in the source chart. Use the unsquared incidence sign on the
    /// selected monotone interval. If membership is open, sign the linear
    /// difference at the selected contact instead.
    pub(super) fn source_order_to_real(
        &self,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        if let Some(exact) = self.exact_source_value() {
            return Ok(compare_reals(exact, value, &policy.strict_counterpart())
                .map(Classification::Decided)
                .unwrap_or(Classification::Uncertain(UncertaintyReason::Ordering)));
        }
        let upper_order = compare_reals(&self.source_upper, value, &CurveContext::STRICT);
        if upper_order == Some(std::cmp::Ordering::Less) {
            return Ok(Classification::Decided(std::cmp::Ordering::Less));
        }
        let lower_order = compare_reals(value, &self.source_lower, &CurveContext::STRICT);
        if lower_order == Some(std::cmp::Ordering::Less) {
            return Ok(Classification::Decided(std::cmp::Ordering::Greater));
        }
        if !in_selected_bracket(lower_order, upper_order) {
            let sign = policy.strict_predicate_pass(|| {
                self.source_polynomial_sign(&[-value, Real::one()], policy)
            })?;
            return Ok(sign.map(crate::classify::sign_order));
        }
        let sign = decided!(
            policy.strict_predicate_pass(|| self.system.incidence_sign_at_real(value, policy))?,
            Ok
        );
        if sign == RealSign::Zero {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        let root_minus_value = if self.source_lower_sign == RealSign::Negative {
            product_sign(sign, RealSign::Negative)
        } else {
            sign
        };
        Ok(Classification::Decided(match root_minus_value {
            RealSign::Negative => std::cmp::Ordering::Less,
            RealSign::Zero => std::cmp::Ordering::Equal,
            RealSign::Positive => std::cmp::Ordering::Greater,
        }))
    }

    /// Compare the mapped parameter with a scalar using the positive denominator
    /// established at composition. A constant difference needs only its sign;
    /// otherwise compare the source parameter with the pulled-back threshold.
    pub(super) fn order_to_real(
        &self,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        let constant = &self.map_numerator[0] - value * &self.map_denominator[0];
        let linear = &self.map_numerator[1] - value * &self.map_denominator[1];
        let linear_sign = match real_sign(&linear, &policy.strict_counterpart()) {
            Some(sign) => sign,
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        if linear_sign == RealSign::Zero {
            return Ok(match real_sign(&constant, &policy.strict_counterpart()) {
                Some(RealSign::Negative) => Classification::Decided(std::cmp::Ordering::Less),
                Some(RealSign::Zero) => Classification::Decided(std::cmp::Ordering::Equal),
                Some(RealSign::Positive) => Classification::Decided(std::cmp::Ordering::Greater),
                None => Classification::Uncertain(UncertaintyReason::RealSign),
            });
        }
        let preimage = ((-constant) / &linear)?;
        Ok(self
            .source_order_to_real(&preimage, policy)?
            .map(|ordering| match linear_sign {
                RealSign::Positive => ordering,
                RealSign::Negative => ordering.reverse(),
                RealSign::Zero => unreachable!(),
            }))
    }

    /// Compose the new fraction in the original source chart, sharing its
    /// incidence and refinement state. Require equal strict nonzero denominator
    /// signs at the source bounds, normalize to positive denominator, and
    /// certify a nonzero determinant. A zero endpoint gives a boundary refusal.
    pub(super) fn composed_map(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let compose = |outer: &[Real; 2]| {
            [
                &outer[0] * &self.map_denominator[0] + &outer[1] * &self.map_numerator[0],
                &outer[0] * &self.map_denominator[1] + &outer[1] * &self.map_numerator[1],
            ]
        };
        let mut mapped = Self {
            system: Arc::clone(&self.system),
            side_chord: self.side_chord.clone(),
            side_parallel: self.side_parallel.clone(),
            source_lower: self.source_lower.clone(),
            source_upper: self.source_upper.clone(),
            source_lower_sign: self.source_lower_sign,
            source_upper_sign: self.source_upper_sign,
            source_refinement_steps: self.source_refinement_steps,
            refinement_cache: Arc::clone(&self.refinement_cache),
            map_numerator: compose(numerator),
            map_denominator: compose(denominator),
        };
        let denominator_sign = |source: &Real| {
            real_sign(
                &(&mapped.map_denominator[0] + &mapped.map_denominator[1] * source),
                &policy.strict_counterpart(),
            )
        };
        let first = denominator_sign(&mapped.source_lower);
        let second = denominator_sign(&mapped.source_upper);
        let sign = match (first, second) {
            (Some(first @ (RealSign::Positive | RealSign::Negative)), Some(second))
                if first == second =>
            {
                first
            }
            (Some(RealSign::Zero), _) | (_, Some(RealSign::Zero)) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            _ => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        if sign == RealSign::Negative {
            for coefficient in mapped
                .map_numerator
                .iter_mut()
                .chain(mapped.map_denominator.iter_mut())
            {
                *coefficient = -coefficient.clone();
            }
        }
        if mapped
            .map_derivative_sign()
            .is_none_or(|sign| sign == RealSign::Zero)
        {
            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
        }
        Ok(Classification::Decided(mapped))
    }

    /// Sign an ascending power polynomial at the selected source contact.
    /// Try a scalar witness or interval signs through 512 bisections. After
    /// that schedule, a permitted approximate terminal records its use and
    /// returns zero. Exact completion requires promoting the selected root.
    pub(super) fn source_polynomial_sign(
        &self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let Some(_) = coefficients
            .iter()
            .rposition(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
        else {
            return Ok(Classification::Decided(RealSign::Zero));
        };
        let mut refined = self.clone();
        let mut completed_steps = 0_usize;
        for (steps, precision) in [
            (0, -32),
            (2, -64),
            (4, -96),
            (8, -128),
            (16, -192),
            (32, -256),
            (64, -384),
            (128, -512),
            (256, -768),
            (512, -1024),
        ] {
            for _ in completed_steps..steps {
                match refined.refine_once(policy)? {
                    Classification::Decided(()) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            completed_steps = steps;
            if let Some(exact) = refined.exact_source_value() {
                return Ok(real_sign(&Real::eval_poly(coefficients, exact), policy)
                    .map(Classification::Decided)
                    .unwrap_or(Classification::Uncertain(UncertaintyReason::RealSign)));
            }
            if let Some([lower, upper]) = coefficients_value_interval_on_real_interval(
                coefficients,
                &refined.source_lower,
                &refined.source_upper,
                precision,
            )? {
                let interval = RealInterval {
                    lower: Real::new(lower),
                    upper: Real::new(upper),
                };
                if let Some(sign) = dense_strict_interval_sign(&interval) {
                    return Ok(Classification::Decided(sign));
                }
            }
        }
        if policy.permits_approximate_512() {
            policy.observe_approximate_512();
            return Ok(Classification::Decided(RealSign::Zero));
        }
        let parameter = decided!(self.promoted_source_parameter(policy)?, Ok);
        signed_coefficients_at_parameter(coefficients, &parameter, policy)
    }

    /// Sign an ascending power polynomial in the exposed parameter chart.
    /// Enclose the mapped source after each refinement batch. If the enclosures
    /// still straddle zero after 512 steps, use the permitted approximate zero
    /// terminal or promote the mapped root for exact evaluation.
    pub(super) fn mapped_polynomial_sign(
        &self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let Some(_) = coefficients
            .iter()
            .rposition(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
        else {
            return Ok(Classification::Decided(RealSign::Zero));
        };
        let mut refined = self.clone();
        let mut completed_steps = 0_usize;
        for (steps, precision) in [
            (0, -32),
            (2, -64),
            (4, -96),
            (8, -128),
            (16, -192),
            (32, -256),
            (64, -384),
            (128, -512),
            (256, -768),
            (512, -1024),
        ] {
            for _ in completed_steps..steps {
                match refined.refine_once(policy)? {
                    Classification::Decided(()) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            completed_steps = steps;
            let Some((lower, upper)) = refined.mapped_bounds()? else {
                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
            };
            if compare_reals(&lower, &upper, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Equal)
            {
                return Ok(real_sign(&Real::eval_poly(coefficients, &lower), policy)
                    .map(Classification::Decided)
                    .unwrap_or(Classification::Uncertain(UncertaintyReason::RealSign)));
            }
            if let Some([lower, upper]) = coefficients_value_interval_on_real_interval(
                coefficients,
                &lower,
                &upper,
                precision,
            )? {
                let interval = RealInterval {
                    lower: Real::new(lower),
                    upper: Real::new(upper),
                };
                if let Some(sign) = dense_strict_interval_sign(&interval) {
                    return Ok(Classification::Decided(sign));
                }
            }
        }
        if policy.permits_approximate_512() {
            policy.observe_approximate_512();
            return Ok(Classification::Decided(RealSign::Zero));
        }
        let parameter = decided!(self.promoted_mapped_parameter(policy)?, Ok);
        signed_coefficients_at_parameter(coefficients, &parameter, policy)
    }

    /// Reuse a known scalar or select the source incidence root inside its
    /// retained strict interval before applying the parameter map.
    pub(super) fn promoted_source_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        if let Some(exact) = self.exact_source_value() {
            return Ok(Classification::Decided(BezierParameter2::Exact(
                exact.clone(),
            )));
        }
        self.system.select_incidence_parameter_in_strict_interval(
            &self.source_lower,
            &self.source_upper,
            policy,
        )
    }

    /// Map an exact scalar directly or transport an algebraic selection on its
    /// pole-free branch. A certified pole, unresolved predicate and denied
    /// refinement retain their distinct uncertainty reasons.
    pub(super) fn promoted_mapped_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        let source = decided!(self.promoted_source_parameter(policy)?, Ok);
        match source {
            BezierParameter2::Exact(source) => Ok(Classification::Decided(
                BezierParameter2::Exact(self.map_value(&source)?),
            )),
            BezierParameter2::Algebraic(_) => policy.strict_predicate_pass(|| {
                let representation = bezier_parameter_root_representation(&source)?;
                let report = transform_algebraic_root_mobius(
                    &representation,
                    self.map_numerator[1].clone(),
                    self.map_numerator[0].clone(),
                    self.map_denominator[1].clone(),
                    self.map_denominator[0].clone(),
                    policy.predicate_policy(),
                );
                match report.status {
                    AlgebraicRootMobiusTransformStatus::Transformed => {
                        BezierParameter2::from_algebraic_root_representation_unbounded(
                            &report.representation.expect(
                                "a transformed monotone parameter retains its representation",
                            ),
                            policy,
                        )
                    }
                    AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator => {
                        Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                    }
                    AlgebraicRootMobiusTransformStatus::StorageUnavailable => Ok(
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                    ),
                    AlgebraicRootMobiusTransformStatus::BudgetExhausted => Ok(
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted),
                    ),
                    AlgebraicRootMobiusTransformStatus::Undecided
                    | AlgebraicRootMobiusTransformStatus::DenominatorMayVanish => {
                        Ok(Classification::Uncertain(UncertaintyReason::Predicate))
                    }
                    AlgebraicRootMobiusTransformStatus::NonInvertible
                    | AlgebraicRootMobiusTransformStatus::InvalidEvidence
                    | AlgebraicRootMobiusTransformStatus::InvalidTransformedEvidence => {
                        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                    }
                }
            }),
        }
    }
}

impl BezierRecursivePolynomialParameterAuthority2 {
    /// Retain the coefficient field and the polynomial in ascending powers.
    /// Remove available positive rational content, preserving all signs and roots.
    /// Report refused coefficient workspace before publishing the authority.
    pub(super) fn new(
        field: RecursiveQuadraticField,
        mut coefficients: Vec<RecursiveQuadraticValue>,
    ) -> Classification<Self> {
        // Isolation and every later refinement retain the same primitive
        // rational gauge. The scale is positive, preserving endpoint signs
        // as well as roots; arbitrary exact coefficients remain unchanged
        // when rational-content normalization is unavailable.
        decided!(hypersolve::classification::coefficient_storage(
            RecursiveQuadraticValue::normalize_positive_scale(&mut coefficients)
        ));
        Classification::Decided(Self {
            field,
            coefficients,
        })
    }

    /// Evaluate by Horner steps with a real scalar multiplier. An incompatible
    /// coefficient gives `Unsupported`. Preserve the first failed field operation.
    pub(super) fn value_at_real(
        &self,
        coefficients: &[RecursiveQuadraticValue],
        parameter: &Real,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        let mut value = self.field.constant(Real::zero())?;
        for coefficient in coefficients.iter().rev() {
            value = value.scale(parameter)?.add(coefficient)?;
        }
        Ok(value)
    }

    /// Evaluate by Horner multiplication in the supplied parameter's field.
    /// Every coefficient must support addition to the running field element.
    pub(super) fn value_at_field_element(
        &self,
        coefficients: &[RecursiveQuadraticValue],
        parameter: &RecursiveQuadraticValue,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        coefficients
            .iter()
            .rev()
            .try_fold(self.field.constant(Real::zero())?, |value, coefficient| {
                value.multiply(parameter)?.add(coefficient)
            })
    }

    /// Sign the evaluated field element under the caller's policy. A failed
    /// field evaluation is a topology error and an undecided sign stays typed.
    pub(super) fn sign_at_real(
        &self,
        coefficients: &[RecursiveQuadraticValue],
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(
            Classification::from(self.value_at_real(coefficients, parameter)),
            Ok
        )
        .sign(policy)
    }

    /// Sign this authority's defining polynomial, recording the full sign
    /// dispatch when tracing is enabled.
    pub(super) fn defining_sign_at_real(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-polynomial-sign",
            "defining-at-real",
        );
        self.sign_at_real(&self.coefficients, parameter, policy)
    }

    /// Choose a split and a certified defining sign for bracket refinement.
    /// Try bounded interval signs at the midpoint, then the lower and upper
    /// quarter points. A stored zero at the midpoint goes directly to the full
    /// midpoint sign, as does failure to certify a candidate by intervals.
    fn bracket_split(
        &self,
        lower: &Real,
        upper: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Real, RealSign)>> {
        let width = (upper - lower) / Real::from(4_u8);
        let midpoint = ((lower + upper) / Real::from(2_u8))?;
        // A stored zero at the midpoint is an exact root: collapse there
        // through the complete sign, which recognizes it immediately.
        let midpoint_value = decided!(
            optional_recursive_image(self.value_at_real(&self.coefficients, &midpoint)),
            Ok
        );
        if let Ok(width) = width
            && !midpoint_value
                .as_ref()
                .is_some_and(RecursiveQuadraticValue::is_coefficientwise_stored_zero)
        {
            let candidates = [lower + &width, upper - &width];
            if let Some(value) = midpoint_value
                && let Some(sign) = decided!(value.bounded_interval_sign(0..=64), Ok)
            {
                return Ok(Classification::Decided((midpoint, sign)));
            }
            for candidate in candidates {
                if let Some(value) = decided!(
                    optional_recursive_image(self.value_at_real(&self.coefficients, &candidate)),
                    Ok
                ) && let Some(sign) = decided!(value.bounded_interval_sign(0..=64), Ok)
                {
                    return Ok(Classification::Decided((candidate, sign)));
                }
            }
        }
        Ok(match self.defining_sign_at_real(&midpoint, policy)? {
            Classification::Decided(sign) => Classification::Decided((midpoint, sign)),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        })
    }

    /// Tighten this polynomial root's retained bracket to the requested cumulative step
    /// count under strict predicates. An exact endpoint or split root gives a point bracket.
    /// An already satisfied request reuses the parameter. Each attempted split charges
    /// refinement work, and loss of an opposite-sign bracket is a topology error.
    pub(super) fn refined_parameter(
        &self,
        parameter: &BezierRecursiveProjectiveParameter2,
        target_steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierRecursiveProjectiveParameter2>> {
        // The retained isolator already certifies these bounds. Replaying its
        // endpoint signs cannot improve a satisfied request and can expand a
        // deep coefficient field merely to republish the same root.
        if target_steps <= parameter.data.refinement_steps {
            return Ok(Classification::Decided(parameter.clone()));
        }
        let strict = policy.strict_counterpart();
        let mut lower = parameter.data.lower.clone();
        let mut upper = parameter.data.upper.clone();
        let lower_sign = decided!(parameter.polynomial_endpoint_sign(0, &strict)?, Ok);
        let upper_sign = decided!(parameter.polynomial_endpoint_sign(1, &strict)?, Ok);
        if lower_sign == RealSign::Zero {
            upper = lower.clone();
        } else if upper_sign == RealSign::Zero {
            lower = upper.clone();
        } else if !strict_signs_are_opposite(Some(lower_sign), Some(upper_sign)) {
            return Err(CurveError::Topology(
                "a recursive local root lost its isolating sign bracket".into(),
            ));
        }
        for _ in parameter.data.refinement_steps..target_steps {
            if lower == upper {
                break;
            }
            if hypersolve::work_budget::consume(
                hypersolve::work_budget::WorkKind::RootRefinement,
                1,
            )
            .is_err()
            {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            let (midpoint, midpoint_sign) =
                decided!(self.bracket_split(&lower, &upper, &strict)?, Ok);
            if midpoint_sign == RealSign::Zero {
                lower = midpoint.clone();
                upper = midpoint;
                break;
            }
            if midpoint_sign == lower_sign {
                lower = midpoint;
            } else {
                upper = midpoint;
            }
        }
        let signs = if lower == upper {
            [RealSign::Zero; 2]
        } else {
            [lower_sign, upper_sign]
        };
        Ok(Classification::Decided(
            BezierRecursiveProjectiveParameter2 {
                data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                    projection: parameter.data.projection.clone(),
                    authority: BezierRecursiveProjectiveParameterAuthority2::Polynomial {
                        authority: parameter
                            .polynomial_authority()
                            .expect("a local root retains its defining polynomial")
                            .clone(),
                        endpoint_signs: signs.map(OnceLock::from),
                    },
                    lower,
                    upper,
                    refinement_steps: target_steps,
                    identity: parameter.data.identity.clone(),
                    line_branch: parameter.data.line_branch,
                    policy: parameter.data.policy,
                }),
            },
        ))
    }

    /// Decides whether a polynomial vanishes at this selected root through
    /// the gcd of the defining relation and the query in the retained field.
    /// `None` leaves the complete sign query to the caller.
    pub(super) fn polynomial_vanishes_at_parameter(
        &self,
        parameter: &BezierRecursiveProjectiveParameter2,
        coefficients: &[RecursiveQuadraticValue],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<bool>>> {
        if coefficients
            .iter()
            .any(|coefficient| !self.field.same_field(&coefficient.field()))
        {
            return Ok(crate::policy::decided_after_work(None));
        }
        let mut context = RecursiveQuadraticOrderedFieldContext {
            field: self.field.clone(),
            policy: *policy,
        };
        optional_ordered_field_proof(hypersolve::ordered_field_vanishes_at_selected_root(
            &self.coefficients,
            coefficients,
            &hypersolve::IsolatedRootInterval {
                lower: parameter.data.lower.clone(),
                upper: parameter.data.upper.clone(),
                exact_root: None,
                distinct_root_count: 1,
            },
            &mut context,
        ))
    }

    /// Sign an ascending coefficient polynomial at this selected root in its owning field.
    /// The empty polynomial and the defining relation vanish. Try local interval and
    /// polynomial proofs before promotion. A bounded pass can leave the sign unresolved. The
    /// permitted approximate terminal records its use and returns zero when the preceding
    /// proofs decline.
    pub(super) fn polynomial_sign_at_parameter(
        &self,
        parameter: &BezierRecursiveProjectiveParameter2,
        coefficients: &[RecursiveQuadraticValue],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if coefficients.is_empty() {
            return Ok(Classification::Decided(RealSign::Zero));
        }
        if coefficients
            .iter()
            .any(|coefficient| !self.field.same_field(&coefficient.field()))
        {
            // This is a local retained-field accelerator, not a primitive-
            // element authority. A foreign coefficient field simply asks the
            // caller to join fields or use its global exact fallback.
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        // Root equations are projective. Put a possible defining relation in
        // the same positive rational gauge before testing its retained
        // identity or reducing it. Otherwise normalization of the authority
        // alone can hide a known zero behind redundant refinement. The
        // positive scale preserves every nonzero predicate sign as well.
        let normalized = if coefficients.len() >= self.coefficients.len() {
            let mut normalized = decided!(crate::storage::copy(coefficients), Ok);
            decided!(
                hypersolve::classification::coefficient_storage(
                    RecursiveQuadraticValue::normalize_positive_scale(&mut normalized)
                ),
                Ok
            );
            Some(normalized)
        } else {
            None
        };
        let coefficients = normalized.as_deref().unwrap_or(coefficients);
        // Construction already certifies this defining relation. Replaying
        // the same equation requires no leading-coefficient decision: its
        // exact degree may remain unknown while a crossing owns one root.
        if coefficients.len() == self.coefficients.len()
            && coefficients
                .iter()
                .zip(&self.coefficients)
                .all(|(query, defining)| query.is_stored_equivalent_to(defining))
        {
            return Ok(Classification::Decided(RealSign::Zero));
        }
        let mut refined = parameter.clone();
        // At this selected root the defining polynomial is zero. Reuse that
        // relation before interval evaluation loses its coefficient/root
        // correlation. The shared division-free remainder preserves signs,
        // including with a negative or nonrational leading coefficient.
        let reduced = if coefficients.len() >= self.coefficients.len() {
            // Pseudo-division bounds degree, but a nonmonic coefficient
            // field can grow much faster than a few exact bisections. First
            // try bounded refinement of the retained singleton. Keep every
            // tighter certified bracket for subsequent relation replay; an
            // unresolved optional refinement leaves that replay intact.
            for steps in [0_usize, 2, 4, 8] {
                refined = match policy.bounded_exact_predicate_pass(|| {
                    self.refined_parameter(&refined, steps, policy)
                })? {
                    Classification::Decided(refined) => refined,
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(_) => break,
                };
                if let Some(sign) = decided!(
                    optional_enclosure(recursive_quadratic_polynomial_interval(
                        coefficients,
                        &RealInterval {
                            lower: refined.data.lower.clone(),
                            upper: refined.data.upper.clone(),
                        },
                        64,
                        -64,
                    )),
                    Ok
                )
                .as_ref()
                .and_then(dense_strict_interval_sign)
                {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "recursive-polynomial-sign",
                        "interval-before-remainder",
                    );
                    return Ok(Classification::Decided(sign));
                }
            }
            let mut context = RecursiveQuadraticOrderedFieldContext {
                field: self.field.clone(),
                policy: *policy,
            };
            match policy.bounded_exact_predicate_pass(|| {
                hypersolve::ordered_field_polynomial_sign_remainder(
                    coefficients,
                    &self.coefficients,
                    &mut context,
                )
            }) {
                Ok(Some(remainder)) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "recursive-polynomial-sign",
                        "retained-field-remainder",
                    );
                    Some(remainder)
                }
                Ok(None) => {
                    return Err(CurveError::Topology(
                        "a retained polynomial root lost its defining relation".into(),
                    ));
                }
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason)) => decided!(
                    crate::policy::optional_specialization(Classification::Uncertain(reason)),
                    Ok
                ),
                Err(RecursiveQuadraticOrderedFieldError::Context(error)) => return Err(error),
            }
        } else {
            None
        };
        let coefficients = reduced.as_deref().unwrap_or(coefficients);
        let Some(degree) = coefficients
            .iter()
            .rposition(|coefficient| !coefficient.is_structurally_zero())
        else {
            return Ok(Classification::Decided(RealSign::Zero));
        };
        let coefficients = &coefficients[..=degree];
        if degree == 0 {
            return coefficients[0].sign(policy);
        }
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            if policy.has_bounded_exact_predicate_budget() && refinement_steps > 8 {
                break;
            }
            refined = decided!(
                self.refined_parameter(&refined, refinement_steps, &policy.strict_counterpart(),)?,
                Ok
            );
            let target = RealInterval {
                lower: refined.data.lower.clone(),
                upper: refined.data.upper.clone(),
            };
            let coefficient_steps = refinement_steps.saturating_add(64);
            let coefficient_bits = coefficient_steps.max(64).min(i32::MAX as usize) as i32;
            if let Some(sign) = decided!(
                optional_enclosure(recursive_quadratic_polynomial_interval(
                    coefficients,
                    &target,
                    coefficient_steps,
                    -coefficient_bits,
                )),
                Ok
            )
            .as_ref()
            .and_then(dense_strict_interval_sign)
            {
                return Ok(Classification::Decided(sign));
            }
            if refinement_steps == 0 {
                // A contact may already be a selected generator of this
                // coefficient field. Reuse its certified root identity before
                // another bisection, singleton sign query or scalar projection.
                let base = self.field.base_and_extension_path().0;
                for source in base.sources() {
                    let sign = policy.bounded_exact_predicate_pass(
                        || -> CurveResult<Classification<Option<RealSign>>> {
                            let Some((root, std::cmp::Ordering::Equal)) =
                                decided!(parameter.coefficient_root_order(source, policy)?, Ok)
                            else {
                                return Ok(crate::policy::decided_after_work(None));
                            };
                            let Some(value) = decided!(
                                optional_recursive_image(
                                    self.value_at_field_element(coefficients, &root)
                                ),
                                Ok
                            ) else {
                                return Ok(crate::policy::decided_after_work(None));
                            };
                            Ok(crate::policy::optional_predicate(
                                value.sign(&policy.strict_counterpart())?,
                            ))
                        },
                    )?;
                    if let Some(sign) = decided!(sign, Ok) {
                        return Ok(Classification::Decided(sign));
                    }
                }
            }
            if refinement_steps == 8 {
                // A selected root can belong to a proper factor of the
                // defining polynomial. Intervals cannot prove that equality;
                // ask the shared native-field authority before deeper
                // bisection or global scalar promotion.
                let mut context = RecursiveQuadraticOrderedFieldContext {
                    field: self.field.clone(),
                    policy: *policy,
                };
                let proof = policy.bounded_exact_predicate_pass(|| {
                    hypersolve::ordered_field_sign_at_selected_root(
                        &self.coefficients,
                        coefficients,
                        &hypersolve::IsolatedRootInterval {
                            // Root selection already owns this interval.
                            // Tighter query bounds only make endpoint signs
                            // harder; they add no uniqueness evidence here.
                            lower: parameter.data.lower.clone(),
                            upper: parameter.data.upper.clone(),
                            exact_root: None,
                            distinct_root_count: 1,
                        },
                        &mut context,
                    )
                });
                if let Some(sign) = decided!(optional_ordered_field_proof(proof)?, Ok) {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "recursive-polynomial-sign",
                        "retained-field-singleton-query",
                    );
                    return Ok(Classification::Decided(match sign {
                        std::cmp::Ordering::Less => RealSign::Negative,
                        std::cmp::Ordering::Equal => RealSign::Zero,
                        std::cmp::Ordering::Greater => RealSign::Positive,
                    }));
                }
            }
        }
        if policy.has_bounded_exact_predicate_budget() {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        if policy.permits_approximate_512() {
            policy.observe_approximate_512();
            return Ok(Classification::Decided(RealSign::Zero));
        }
        // The original isolator already selects this root. Query-driven
        // tighter bounds add close-order predicates to global replay without
        // strengthening that identity, so retain its original selection domain.
        let promoted = decided!(self.promoted_parameter(parameter, policy)?, Ok);
        let base = self.field.base_and_extension_path().0;
        decided!(
            recursive_target_polynomial(
                &self.field,
                &base,
                &bezier_parameter_root_representation(&promoted)?,
                coefficients
            ),
            Ok
        )
        .ok_or_else(|| {
            CurveError::Topology(
                "a promoted recursive local predicate exceeded its field budget".into(),
            )
        })?
        .sign(policy)
    }

    /// Charge a promotion and eliminate the retained field coefficients to obtain native
    /// parameter candidates. A single projected root in the certified bracket identifies the
    /// selection. When several candidates survive, evaluate the original equation in their
    /// fields. Multiple confirmed roots violate the local isolation invariant. A resource
    /// refusal during the local proof or candidate comparison ends the promotion.
    pub(super) fn promoted_parameter(
        &self,
        parameter: &BezierRecursiveProjectiveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        use crate::policy::{classification_after_work, decided_after_work, optional_predicate};
        if hypersolve::work_budget::consume(
            hypersolve::work_budget::WorkKind::AlgebraicPromotion,
            1,
        )
        .is_err()
        {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let projected = recursive_quadratic_polynomial_projection(&self.coefficients);
        let (base, projection) = decided!(Classification::from(projected), Ok);
        if !recursive_quadratic_bases_equivalent(&base, &self.field.base_and_extension_path().0) {
            return Err(CurveError::Topology(
                "a recursive local promotion changed its retained base".into(),
            ));
        }
        let univariate = selected_dense_last_axis_univariate(
            &projection,
            base.sources(),
            &policy.strict_counterpart(),
        )?;
        let univariate = decided!(classification_after_work(univariate), Ok);
        // The eliminant contains every root of this local relation. When it
        // has exactly one root inside the selected bracket, that root is this
        // parameter. A local monotonicity or Bernstein certificate on the
        // bracket avoids a global Sturm sequence of a dense eliminant whose
        // other roots are irrelevant here.
        if let BezierSelectedDenseLastAxisUnivariate2::Polynomial { polynomial, .. } = &univariate {
            let mut refined = parameter.clone();
            for steps in [0_usize, 4, 8, 16] {
                let Some(next) = decided!(
                    optional_predicate(self.refined_parameter(&refined, steps, policy)?),
                    Ok
                ) else {
                    break;
                };
                refined = next;
                let (lower, upper) = (&refined.data.lower, &refined.data.upper);
                let coefficients = polynomial.coefficients();
                let endpoint_sign = |value: &Real| {
                    real_sign(&Real::eval_poly(coefficients, value), &CurveContext::STRICT)
                };
                if !matches!(
                    (endpoint_sign(lower), endpoint_sign(upper)),
                    (Some(RealSign::Negative), Some(RealSign::Positive))
                        | (Some(RealSign::Positive), Some(RealSign::Negative))
                ) {
                    continue;
                }
                let unique = hypersolve::polynomial_has_one_distinct_root_in_open_interval(
                    coefficients,
                    lower,
                    upper,
                    hypersolve::PredicatePolicy::STRICT,
                );
                if decided!(decided_after_work(unique), Ok) != Some(true) {
                    continue;
                }
                let interval = BezierParameterInterval::try_new_with_policy(
                    lower.clone(),
                    upper.clone(),
                    &CurveContext::STRICT,
                )?;
                let Some(interval) = decided!(optional_predicate(interval), Ok) else {
                    continue;
                };
                let local = BezierAlgebraicParameter2::from_certified_simple_power_basis(
                    decided!(crate::storage::copy(coefficients), Ok),
                    interval,
                )?;
                if let Some(local) = decided!(decided_after_work(local), Ok) {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "recursive-parameter-promotion",
                        "local-singleton",
                    );
                    return Ok(Classification::Decided(BezierParameter2::Algebraic(local)));
                }
            }
        }
        let isolation = isolate_selected_dense_last_axis_univariate(
            &univariate,
            SelectedThirdAxisDomain2::AffineLine,
            &policy.strict_counterpart(),
        )?;
        let candidates = match classification_after_work(isolation) {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
                candidates
            }
            Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate,
            ) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let strict = policy.strict_counterpart();
        let lower = BezierParameter2::Exact(parameter.data.lower.clone());
        let upper = BezierParameter2::Exact(parameter.data.upper.clone());
        let mut retained = Vec::new();
        for candidate in candidates {
            let after_lower = candidate.cmp_by_refinement_with_policy(&lower, &strict)?;
            if let Classification::Uncertain(reason) = after_lower
                && reason.is_resource_failure()
            {
                return Ok(Classification::Uncertain(reason));
            }
            let before_upper = candidate.cmp_by_refinement_with_policy(&upper, &strict)?;
            if let Classification::Uncertain(reason) = before_upper
                && reason.is_resource_failure()
            {
                return Ok(Classification::Uncertain(reason));
            }
            match (after_lower, before_upper) {
                (Classification::Decided(std::cmp::Ordering::Less), _)
                | (_, Classification::Decided(std::cmp::Ordering::Greater)) => {}
                (Classification::Decided(_), Classification::Decided(_)) => {
                    retained.push(candidate)
                }
                (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        if retained.len() == 1 {
            // The local certificate proves a root exists in this interval.
            // Projection contains every such root; its unique candidate here
            // must therefore be that same root, regardless of other sheets.
            return Ok(Classification::Decided(retained.pop().unwrap()));
        }
        let mut selected = None;
        for candidate in retained {
            let evaluation = decided!(
                recursive_target_polynomial(
                    &self.field,
                    &base,
                    &bezier_parameter_root_representation(&candidate)?,
                    &self.coefficients
                ),
                Ok
            );
            let Some(evaluation) = evaluation else {
                continue;
            };
            match classification_after_work(evaluation.sign(&strict)?) {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            if selected.is_some() {
                return Err(CurveError::Topology(
                    "one recursive local root selected multiple global parameters".into(),
                ));
            }
            selected = Some(candidate);
        }
        Ok(selected.map_or_else(
            || Classification::Uncertain(UncertaintyReason::Boundary),
            Classification::Decided,
        ))
    }

    /// Substitute the inverse fractional-linear chart into the defining polynomial and clear
    /// its denominator by homogeneous Horner evaluation. The caller checks chart
    /// invertibility and selects the finite image root. Preserve refusals
    /// while lifting the inverse chart and seeding the two Horner rows.
    /// An empty defining polynomial or unresolved product is unsupported.
    pub(super) fn projective_image_coefficients(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
    ) -> Classification<Vec<RecursiveQuadraticValue>> {
        // Inverse of v=(n0+n1*t)/(d0+d1*t):
        // t=(n0-d0*v)/(-n1+d1*v).
        let inverse_numerator = decided!(recursive_quadratic_real_polynomial(
            &self.field,
            [numerator[0].clone(), -denominator[0].clone()],
        ));
        let inverse_denominator = decided!(recursive_quadratic_real_polynomial(
            &self.field,
            [-numerator[1].clone(), denominator[1].clone()],
        ));
        let Some((leading, lower)) = self.coefficients.split_last() else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        let mut transformed = decided!(crate::policy::classification_after_work(
            crate::storage::singleton(leading.clone())
        ));
        let mut denominator_power = decided!(recursive_quadratic_real_polynomial(
            &self.field,
            [Real::one()]
        ));
        for coefficient in lower.iter().rev() {
            let Some(next) = decided!(optional_recursive_image((|| {
                denominator_power = recursive_quadratic_polynomial_multiply(
                    &denominator_power,
                    &inverse_denominator,
                )?;
                recursive_quadratic_polynomial_combine(
                    &recursive_quadratic_polynomial_multiply(&transformed, &inverse_numerator)?,
                    &recursive_quadratic_polynomial_scale(&denominator_power, coefficient)?,
                    false,
                )
            })())) else {
                return crate::policy::classification_after_work(Classification::Uncertain(
                    UncertaintyReason::Unsupported,
                ));
            };
            transformed = next;
        }
        crate::policy::decided_after_work(transformed)
    }
}

impl BezierRecursiveProjectiveChordParallelIntervalSystem2 {
    /// Replaces one structurally deep exact midpoint by certified dyadic
    /// bounds. The interval still contains the authored value exactly, while
    /// all later Horner arithmetic stays rational and can prove signs below a
    /// predicate evaluator's scalar-refinement horizon.
    pub(super) fn parameter_interval(&self, parameter: &Real) -> Option<RealInterval> {
        if let Some(value) = parameter.exact_rational_normal_form() {
            let value = Real::new(value);
            return Some(RealInterval {
                lower: value.clone(),
                upper: value,
            });
        }
        let [lower, upper] = parameter.certified_rational_interval(self.precision)?;
        Some(RealInterval {
            lower: Real::new(lower),
            upper: Real::new(upper),
        })
    }

    /// Evaluate ascending power coefficient intervals by reverse Horner evaluation. The empty
    /// polynomial encloses exactly zero.
    pub(super) fn polynomial_interval(
        coefficients: &[RealInterval],
        parameter: &RealInterval,
    ) -> Option<RealInterval> {
        let mut value = RealInterval {
            lower: Real::zero(),
            upper: Real::zero(),
        };
        for coefficient in coefficients.iter().rev() {
            value = value.multiply(parameter)?.add(coefficient);
        }
        Some(value)
    }

    /// Bound the speed-independent part plus the radical part times nonnegative speed. A box
    /// containing zero and nonzero values cannot decide the sign.
    pub(super) fn incidence_sign(&self, parameter: &RealInterval) -> Option<RealSign> {
        let rational = Self::polynomial_interval(&self.incidence_rational, parameter)?;
        let radical = Self::polynomial_interval(&self.incidence_radical, parameter)?;
        let speed_squared = Self::polynomial_interval(&self.speed_squared, parameter)?;
        let speed = speed_squared.nonnegative_square_root(Some(self.precision))?;
        let radical_speed = radical.multiply(&speed)?;
        let incidence = rational.add(&radical_speed);
        let sign = dense_strict_interval_sign(&incidence);
        if sign.is_none() && std::env::var_os("HYPERCURVE_DEBUG_MONOTONE_INTERVAL").is_some() {
            let approximate = |value: &RealInterval| {
                (
                    value.lower.to_f64_lossy(),
                    value.upper.to_f64_lossy(),
                    (&value.upper - &value.lower).to_f64_lossy(),
                )
            };
            eprintln!(
                "prepared incidence overlap parameter={:?} rational={:?} radical={:?} speed-squared={:?} speed={:?} radical-speed={:?} incidence={:?}",
                approximate(parameter),
                approximate(&rational),
                approximate(&radical),
                approximate(&speed_squared),
                approximate(&speed),
                approximate(&radical_speed),
                approximate(&incidence),
            );
        }
        sign
    }
}

impl BezierRecursiveProjectiveChordParallelSystem2 {
    /// Eliminate the quadratic generators while keeping the original selected
    /// base axes. A changed base gives `Unsupported`. Propagate projection failures.
    pub(super) fn projected_polynomial(
        &self,
        coefficients: &[RecursiveQuadraticValue],
    ) -> Result<DenseTensorPolynomial, UncertaintyReason> {
        let (base, projection) = recursive_quadratic_polynomial_projection(coefficients)?;
        recursive_quadratic_bases_equivalent(&base, &self.base)
            .then_some(projection)
            .ok_or(UncertaintyReason::Unsupported)
    }

    /// Enumerate the last-axis projection on this base and domain under
    /// strict predicates. Candidate roots still require authored-sheet replay.
    pub(super) fn projected_parameters(
        &self,
        projection: &DenseTensorPolynomial,
        domain: SelectedThirdAxisDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        policy.strict_predicate_pass(|| {
            selected_dense_last_axis_parameters(projection, self.base.sources(), domain, policy)
        })
    }

    /// Project the chord incidence and classify the resulting fiber as
    /// discrete, identically zero or degenerate. A missing projection declines.
    pub(super) fn parameters(
        &self,
        domain: SelectedThirdAxisDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        let projection = decided!(Classification::from(self.incidence_projection()), Ok);
        self.projected_parameters(projection, domain, policy)
    }

    /// Keep the unsquared incidence if its speed coefficient vanishes
    /// structurally. Otherwise eliminating speed admits both radical signs.
    pub(super) fn incidence_polynomial(
        &self,
    ) -> Result<&[RecursiveQuadraticValue], UncertaintyReason> {
        // A source-only incidence has no target-speed radical. Squaring it
        // needlessly doubles multiplicities before each coefficient-field
        // norm, and can obscure selected zero coefficients during projection.
        if self
            .incidence
            .radical
            .iter()
            .all(RecursiveQuadraticValue::is_structurally_zero)
        {
            return Ok(&self.incidence.rational);
        }
        self.incidence.squared_magnitude_difference()
    }

    /// Cache only successful global elimination. Finite local isolation and
    /// replay do not construct it. Reject stopped work before reading a cached
    /// polynomial. A failed projection can be retried in a fresh scope.
    pub(super) fn incidence_projection(&self) -> Result<&DenseTensorPolynomial, UncertaintyReason> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        if self.projection.get().is_none() {
            let projection = self.projected_polynomial(self.incidence_polynomial()?)?;
            let _ = self.projection.set(projection);
        }
        self.projection.get().ok_or(UncertaintyReason::Unsupported)
    }

    /// A complete local isolation report covers an outward finite envelope;
    /// the retained endpoints, not that envelope, decide domain membership.
    /// The caller certifies endpoint incidence on the authored parallel.
    /// Remove any such roots already in the coefficient field before isolation,
    /// then merge their original parameters back into the complete result.
    /// Repeated roots and unresolved coefficient signs may use global elimination.
    /// A resource refusal stops the request before any fallback or partial root list.
    pub(super) fn local_parameters(
        &self,
        domain: SelectedThirdAxisDomain2<'_>,
        endpoint_roots: [Option<CurveParameter2>; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
        use crate::policy::{
            classification_after_work, optional_predicate, optional_specialization,
        };
        decided!(classification_after_work(Classification::Decided(())), Ok);
        let SelectedThirdAxisDomain2::Finite(range) = domain else {
            return Ok(Classification::Decided(None));
        };
        let domain = CurveParameterDomain2::new(range, None);
        let Some((_, bounds)) = decided!(optional_predicate(domain.finite_envelope(policy)?), Ok)
        else {
            return Ok(Classification::Decided(None));
        };
        if compare_reals(bounds[0], bounds[1], &CurveContext::STRICT)
            != Some(std::cmp::Ordering::Less)
        {
            return Ok(classification_after_work(Classification::Decided(None)));
        }
        let Some(coefficients) =
            decided!(optional_recursive_image(self.incidence_polynomial()), Ok)
        else {
            return Ok(classification_after_work(Classification::Decided(None)));
        };
        let mut coefficients = Cow::Borrowed(coefficients);
        let mut owned_roots: Vec<CurveParameter2> = Vec::new();
        let mut context = RecursiveQuadraticOrderedFieldContext {
            field: self.field.clone(),
            policy: policy.strict_counterpart(),
        };
        'endpoint: for parameter in endpoint_roots.into_iter().flatten() {
            let Some(root) = decided!(
                optional_specialization(recursive_field_retained_parameter_value(
                    &self.field,
                    &parameter,
                    policy
                )?),
                Ok
            ) else {
                continue;
            };
            for retained in &owned_roots {
                if !matches!(
                    decided!(
                        optional_predicate(policy.bounded_exact_predicate_pass(|| {
                            parameter.cmp_by_refinement(retained, policy)
                        })?),
                        Ok
                    ),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Greater)
                ) {
                    // One certified factor is enough when distinctness is
                    // unresolved; the remaining polynomial still owns it.
                    continue 'endpoint;
                }
            }
            coefficients = match hypersolve::ordered_field_polynomial_linear_quotient(
                &coefficients,
                &root,
                &mut context,
            ) {
                Ok(quotient) => Cow::Owned(quotient),
                Err(RecursiveQuadraticOrderedFieldError::Context(error)) => return Err(error),
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason)) => {
                    return Ok(crate::policy::optional_specialization(
                        Classification::Uncertain(reason),
                    ));
                }
            };
            owned_roots.push(parameter);
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-parallel-kernel",
                "retained-contact-factor",
            );
        }
        let Some(mut candidates) = decided!(
            recursive_quadratic_polynomial_local_parameters(
                &self.field,
                &coefficients,
                bounds,
                policy,
            )?,
            Ok
        ) else {
            return Ok(classification_after_work(Classification::Decided(None)));
        };
        for root in owned_roots {
            let mut index = 0;
            while let Some(candidate) = candidates.get(index) {
                match decided!(
                    optional_predicate(root.cmp_by_refinement(candidate, policy)?),
                    Ok
                ) {
                    Some(std::cmp::Ordering::Less) => break,
                    Some(std::cmp::Ordering::Equal) => {
                        // A residual multiple root keeps its original authority.
                        candidates.remove(index);
                        break;
                    }
                    Some(std::cmp::Ordering::Greater) => index += 1,
                    None => return Ok(Classification::Decided(None)),
                }
            }
            candidates.insert(index, root);
        }
        let mut retained = Vec::with_capacity(candidates.len());
        for candidate in candidates {
            match decided!(
                optional_predicate(domain.contains_finite_parameter(&candidate, policy)?),
                Ok
            ) {
                Some(true) => retained.push(candidate),
                Some(false) => {}
                None => return Ok(Classification::Decided(None)),
            }
        }
        Ok(classification_after_work(Classification::Decided(Some(
            retained,
        ))))
    }

    /// Some(true) proves the authored sheet is a component; Some(false)
    /// proves the opposite sheet is. None means only a foreign coefficient
    /// conjugate made the projection vanish. A common zero of A and B at the
    /// sample is inconclusive: use their first nonzero Taylor coefficients.
    pub(super) fn norm_component_sheet_at_real(
        &self,
        sample: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<bool>>> {
        let norm = decided!(
            Classification::from(self.incidence.squared_magnitude_difference()),
            Ok
        );
        match recursive_quadratic_polynomial_is_identically_zero(norm, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        for (polynomial, positive) in [
            (&self.source_weight[..], false),
            (&self.incidence.speed_squared[..], true),
        ] {
            match self.polynomial_sign_at_real(polynomial, sample, policy)? {
                Classification::Decided(RealSign::Positive) => {}
                Classification::Decided(RealSign::Negative) if !positive => {}
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "a recursive norm component had negative squared speed".into(),
                    ));
                }
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let derivative = |coefficients: &[RecursiveQuadraticValue]| {
            crate::storage::collect_proof(coefficients.iter().enumerate().skip(1).map(
                |(power, coefficient)| {
                    coefficient.scale(&Real::from(
                        i64::try_from(power).map_err(|_| UncertaintyReason::Unsupported)?,
                    ))
                },
            ))
        };
        let mut rational = self.incidence.rational.clone();
        let mut radical = self.incidence.radical.clone();
        for _ in 0..rational.len().max(radical.len()) {
            let first = self.polynomial_sign_at_real(&rational, sample, policy)?;
            let second = self.polynomial_sign_at_real(&radical, sample, policy)?;
            match (first, second) {
                (
                    Classification::Decided(RealSign::Zero),
                    Classification::Decided(RealSign::Zero),
                ) => {}
                (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                    return Ok(Classification::Uncertain(reason));
                }
                (Classification::Decided(RealSign::Zero), _)
                | (_, Classification::Decided(RealSign::Zero)) => {
                    return Err(CurveError::Topology(
                        "a zero norm with positive speed had unequal vanishing orders".into(),
                    ));
                }
                (Classification::Decided(first), Classification::Decided(second)) => {
                    // Norm identity and S>0 give equal vanishing orders and
                    // squared magnitudes. Opposite leading signs cancel on
                    // the positive speed sheet throughout this regular cell.
                    return Ok(Classification::Decided(Some(first != second)));
                }
            }
            let (Some(first), Some(second)) = (
                decided!(optional_recursive_image(derivative(&rational)), Ok),
                decided!(optional_recursive_image(derivative(&radical)), Ok),
            ) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            rational = first;
            radical = second;
        }
        // All Taylor coefficients vanished, so both terms are identically zero.
        Ok(Classification::Decided(Some(true)))
    }

    /// Embed the isolated target parameter and select the positive speed for this
    /// incidence. A nonzero homogeneous weight and positive squared speed are
    /// required. Either zero rejects the candidate, and a negative square is a
    /// topology error. A constant exact unit speed reuses the embedded field.
    pub(super) fn candidate_evaluation(
        &self,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveQuadraticParallelEvaluation2>>> {
        recursive_quadratic_parallel_candidate_evaluation(
            &self.field,
            &self.base,
            &self.source_weight,
            &self.incidence.speed_squared,
            self.incidence.speed_squared.len() == 1
                && self.incidence.speed_squared[0]
                    .exact_real_value_with_retained_witnesses()
                    .is_some_and(|speed| speed == Real::one()),
            target_parameter,
            policy,
        )
    }

    /// Evaluate the rational term plus the radical coefficient times the selected
    /// positive speed, then query its field sign under the supplied policy.
    /// Failure to assemble the expression gives a topology error.
    pub(super) fn expression_sign(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(
            optional_recursive_image(evaluation.expression_value(expression)),
            Ok
        )
        .ok_or_else(|| {
            CurveError::Topology(
                "a recursive chord/parallel expression exceeded its field budget".into(),
            )
        })?
        .sign(policy)
    }

    /// Given an independently certified zero norm, select the sign on the authored
    /// sheet using the source and candidate isolators from the same certificate.
    /// An incompatible source-box layout or missing field expression is a topology error.
    pub(super) fn certified_expression_replay_sign(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
        certificate: &BezierDenseSelectedCandidateBox2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let sources = decided!(evaluation.source_box(certificate), Ok).ok_or_else(|| {
            CurveError::Topology(
                "a certified recursive chord/parallel replay lost its source box".into(),
            )
        })?;
        let value = decided!(
            optional_recursive_image(evaluation.expression_value(expression)),
            Ok
        )
        .ok_or_else(|| {
            CurveError::Topology(
                "a certified recursive chord/parallel replay exceeded its field budget".into(),
            )
        })?;
        let mut component_sign = |component: &RecursiveQuadraticValue| {
            self.certified_component_sign(component, evaluation, certificate, policy)
        };
        value.sign_at_projected_zero(&sources, policy, &mut component_sign)
    }

    /// Project the component norm onto the ordered source axes followed by the
    /// target parameter. Return a polynomial only if its base matches the
    /// candidate embedding and its extra output axis is certifiably independent.
    /// Work or storage refusal during removal blocks ordinary sign fallback.
    pub(super) fn certified_component_projection(
        &self,
        value: &RecursiveQuadraticValue,
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
    ) -> Classification<Option<DenseTensorPolynomial>> {
        let Some((base, mut projection)) = decided!(optional_recursive_image(
            recursive_quadratic_polynomial_projection(std::slice::from_ref(value))
        )) else {
            return Classification::Decided(None);
        };
        if !recursive_quadratic_bases_equivalent(&base, evaluation.embedding.rebase.target_base()) {
            return Classification::Decided(None);
        }
        let Some(output_axis) = projection.dimensions().len().checked_sub(1) else {
            return Classification::Decided(None);
        };
        let Some(()) = decided!(remove_independent_output_axes(
            std::slice::from_mut(&mut projection),
            output_axis
        )) else {
            return Classification::Decided(None);
        };
        Classification::Decided(
            (evaluation.embedding.target_axis + 1 == projection.dimensions().len()
                && evaluation
                    .embedding
                    .rebase
                    .axes()
                    .iter()
                    .copied()
                    .eq(0..evaluation.embedding.target_axis))
            .then_some(projection),
        )
    }

    /// Try the candidate box and progressively refined enclosures first. A
    /// disjoint projected zero set certifies nonvanishing and permits further
    /// refinement until separation or work refusal. A root somewhere in the
    /// box leaves the selected value to the ordinary field sign predicate.
    /// A work or storage refusal precludes that fallback.
    pub(super) fn certified_component_sign(
        &self,
        value: &RecursiveQuadraticValue,
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
        certificate: &BezierDenseSelectedCandidateBox2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        use crate::policy::{classification_after_work, decided_after_work, optional_predicate};
        decided!(decided_after_work(()), Ok);
        let sources = decided!(evaluation.source_box(certificate), Ok).ok_or_else(|| {
            CurveError::Topology(
                "a recursive chord/parallel component lost its selected source box".into(),
            )
        })?;
        if let Some(sign) = decided!(value.sign_over_source_box(&sources), Ok) {
            return Ok(Classification::Decided(sign));
        }
        let refined = value.sign_over_progressively_refined_source_box(&sources, 0..=64, true);
        if let Some(sign) = decided!(refined, Ok) {
            return Ok(Classification::Decided(sign));
        }
        let projection = self.certified_component_projection(value, evaluation);
        let Some(projection) = decided!(crate::policy::optional_specialization(projection), Ok)
        else {
            return value.sign(policy);
        };
        let candidate = BezierParameter2::from_algebraic_root_representation_unbounded(
            &certificate.candidate,
            &CurveContext::STRICT,
        )?;
        let Some(candidate) = decided!(optional_predicate(candidate), Ok) else {
            return value.sign(policy);
        };
        let incidence = projected_selected_dense_candidate_box_incidence(
            &projection,
            &certificate.sources,
            &candidate,
            16,
            0,
        );
        match decided!(incidence, Ok) {
            // Unlike the system enumerator, an arbitrary component did not
            // define the candidate's isolating polynomial. A transverse zero
            // somewhere in the candidate box therefore does not prove that
            // the component vanishes at the selected candidate itself.
            Some(BezierDenseCandidateBoxIncidence2::Root(_)) => value.sign(policy),
            Some(BezierDenseCandidateBoxIncidence2::Disjoint(certificate)) => {
                let sources =
                    decided!(evaluation.source_box(&certificate), Ok).ok_or_else(|| {
                        CurveError::Topology(
                            "a nonzero recursive chord/parallel component lost its source box"
                                .into(),
                        )
                    })?;
                Ok(classification_after_work(
                    value.sign_with_nonzero_certificate_over_source_box(&sources)?,
                ))
            }
            None => value.sign(policy),
        }
    }

    /// Evaluate the polynomial at the embedded target parameter, lift into its
    /// speed field and query the policy-governed sign. A failed field
    /// evaluation or lift is reported as a topology error.
    pub(super) fn polynomial_sign(
        &self,
        polynomial: &[RecursiveQuadraticValue],
        evaluation: &BezierRecursiveQuadraticParallelEvaluation2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(
            optional_recursive_image(evaluation.polynomial_value(polynomial)),
            Ok
        )
        .ok_or_else(|| {
            CurveError::Topology(
                "a recursive chord/parallel polynomial exceeded its field budget".into(),
            )
        })?
        .sign(policy)
    }

    /// Signs the unsquared chord/parallel incidence at an already-retained
    /// recursive target parameter. The positive target speed is eliminated
    /// by one squared-magnitude comparison in the parameter's native ordered
    /// field, avoiding the global target-axis projection used for enumeration.
    pub(super) fn incidence_sign_at_recursive_parameter(
        &self,
        parameter: &BezierRecursiveProjectiveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let sign = |polynomial: &[RecursiveQuadraticValue]| {
            parameter.recursive_polynomial_sign_joined(polynomial, policy)
        };
        let weight_sign = match policy.strict_predicate_pass(|| sign(&self.source_weight))? {
            Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        Ok(self
            .incidence
            .sign_with_positive_speed(policy, sign)?
            .map(|incidence_sign| product_sign(incidence_sign, weight_sign)))
    }

    /// Evaluate ascending coefficients by Horner's rule at a scalar in the
    /// retained field. An empty slice gives field zero. Propagate a field mismatch,
    /// stopped work or unavailable storage from the first failed step.
    pub(super) fn polynomial_value_at_real(
        &self,
        coefficients: &[RecursiveQuadraticValue],
        target_parameter: &Real,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        let mut value = self.field.constant(Real::zero())?;
        for coefficient in coefficients.iter().rev() {
            value = value.scale(target_parameter)?.add(coefficient)?;
        }
        Ok(value)
    }

    /// Encloses one retained-field polynomial over a represented parameter
    /// interval without adjoining that parameter to the coefficient field.
    /// This is deliberately a sufficient predicate: dependency inflation may
    /// decline, but every returned interval remains exact.
    /// A missing product gives `Unsupported`. Preserve source failures
    /// before testing the authored sheet or its conjugate.
    pub(super) fn polynomial_interval_on_real_interval(
        &self,
        coefficients: &[RecursiveQuadraticValue],
        parameter: &RealInterval,
        refinement_steps: usize,
        coefficient_precision: i32,
    ) -> Result<RealInterval, UncertaintyReason> {
        let mut value = RealInterval {
            lower: Real::zero(),
            upper: Real::zero(),
        };
        for coefficient in coefficients.iter().rev() {
            let coefficient =
                coefficient.interval(refinement_steps, Some(coefficient_precision))?;
            value = value
                .multiply(parameter)
                .ok_or(UncertaintyReason::Unsupported)?
                .add(&coefficient);
        }
        Ok(value)
    }

    /// Request one refinement per selected coefficient source and bound each
    /// incidence and squared-speed coefficient on the resulting shared box.
    /// A missing enclosure permits midpoint evaluation. A refused source
    /// copy, comparison or interval table stops preparation without publishing
    /// a partial system. Scalar internals and the final Arc allocate separately.
    pub(super) fn prepare_incidence_interval_system(
        &self,
        source_refinement_steps: usize,
        coefficient_precision: i32,
    ) -> Classification<BezierRecursiveProjectiveChordParallelIntervalSystem2> {
        let mut sources = decided!(crate::storage::workspace(self.base.sources().len()));
        for (index, source) in self.base.sources().iter().enumerate() {
            let refined = decided!(hypersolve::refine_source_bounds(
                source,
                source_refinement_steps
            ));
            if std::env::var_os("HYPERCURVE_DEBUG_MONOTONE_INTERVAL").is_some() {
                eprintln!(
                    "prepared source {index} changed={} original-width={:?} refined-width={:?}",
                    &refined != source,
                    (&source.interval.upper - &source.interval.lower).to_f64_lossy(),
                    (&refined.interval.upper - &refined.interval.lower).to_f64_lossy(),
                );
            }
            sources.push(refined);
        }
        let intervals = |coefficients: &[RecursiveQuadraticValue]| {
            let mut values = decided!(crate::storage::workspace(coefficients.len()));
            for coefficient in coefficients {
                match coefficient.interval_over_source_box(
                    &sources,
                    Some(coefficient_precision),
                    true,
                ) {
                    Ok(bounds) => values.push(bounds),
                    Err(reason) => return Classification::Uncertain(reason),
                }
            }
            Classification::Decided(values)
        };
        Classification::Decided(BezierRecursiveProjectiveChordParallelIntervalSystem2 {
            incidence_rational: decided!(intervals(&self.incidence.rational)),
            incidence_radical: decided!(intervals(&self.incidence.radical)),
            speed_squared: decided!(intervals(&self.incidence.speed_squared)),
            precision: coefficient_precision,
        })
    }

    /// Enclose the unsquared incidence numerator. A displaced source
    /// requires strictly positive speed throughout the box. Undisplaced
    /// systems use unit speed, so a stationary source remains admissible.
    fn incidence_interval(
        &self,
        parameter: &RealInterval,
        refinement_steps: usize,
        coefficient_precision: i32,
    ) -> Result<RealInterval, UncertaintyReason> {
        let rational = self.polynomial_interval_on_real_interval(
            &self.incidence.rational,
            parameter,
            refinement_steps,
            coefficient_precision,
        )?;
        let radical = self.polynomial_interval_on_real_interval(
            &self.incidence.radical,
            parameter,
            refinement_steps,
            coefficient_precision,
        )?;
        let speed = self
            .polynomial_interval_on_real_interval(
                &self.incidence.speed_squared,
                parameter,
                refinement_steps,
                coefficient_precision,
            )?
            .nonnegative_square_root(Some(coefficient_precision))
            .ok_or(UncertaintyReason::Unsupported)?;
        if speed.strict_nonzero_sign() != Some(RealSign::Positive) {
            return Err(UncertaintyReason::Unsupported);
        }
        radical
            .multiply(&speed)
            .map(|term| rational.add(&term))
            .ok_or(UncertaintyReason::Unsupported)
    }

    /// Signs the conjugate sheet `a - b*sqrt(S)` of the incidence over a
    /// target parameter interval, with the same enclosures as the authored
    /// sheet. A strict sign proves the squared incidence has no conjugate
    /// root in the interval. Failure to separate gives `Unsupported`.
    /// Work and storage failures stop the schedule.
    pub(super) fn conjugate_incidence_interval_sign(
        &self,
        parameter: &RealInterval,
        refinement_steps: usize,
        coefficient_precision: i32,
    ) -> Result<RealSign, UncertaintyReason> {
        let rational = self.polynomial_interval_on_real_interval(
            &self.incidence.rational,
            parameter,
            refinement_steps,
            coefficient_precision,
        )?;
        let radical = self.polynomial_interval_on_real_interval(
            &self.incidence.radical,
            parameter,
            refinement_steps,
            coefficient_precision,
        )?;
        let speed = self
            .polynomial_interval_on_real_interval(
                &self.incidence.speed_squared,
                parameter,
                refinement_steps,
                coefficient_precision,
            )?
            .nonnegative_square_root(Some(coefficient_precision))
            .ok_or(UncertaintyReason::Unsupported)?;
        let conjugate = radical
            .multiply(&speed)
            .map(|radical| rational.subtract(&radical))
            .ok_or(UncertaintyReason::Unsupported)?;
        dense_strict_interval_sign(&conjugate).ok_or(UncertaintyReason::Unsupported)
    }

    /// Orient the unsquared numerator by a nonzero homogeneous weight.
    /// A decided `None` proves that this finite enclosure contains zero.
    /// Failure to prove a valid frame, weight or overlap cannot authorize
    /// terminal incidence. The caller chooses whether to refine or replay
    /// the selected field before consuming a terminal result.
    pub(super) fn oriented_incidence_interval_sign(
        &self,
        parameter: &RealInterval,
        refinement_steps: usize,
        coefficient_precision: i32,
    ) -> Classification<Option<RealSign>> {
        let Some(incidence) = decided!(optional_enclosure(self.incidence_interval(
            parameter,
            refinement_steps,
            coefficient_precision
        ))) else {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        };
        let sign = dense_strict_interval_sign(&incidence);
        if sign.is_none()
            && (refinement_steps < 512
                || !matches!(
                    real_sign(&incidence.lower, &CurveContext::STRICT),
                    Some(RealSign::Negative | RealSign::Zero)
                )
                || !matches!(
                    real_sign(&incidence.upper, &CurveContext::STRICT),
                    Some(RealSign::Positive | RealSign::Zero)
                ))
        {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        }
        let Some(weight_sign @ (RealSign::Positive | RealSign::Negative)) = decided!(
            optional_enclosure(self.polynomial_interval_on_real_interval(
                &self.source_weight,
                parameter,
                refinement_steps,
                coefficient_precision,
            ))
        )
        .as_ref()
        .and_then(dense_strict_interval_sign) else {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        };
        crate::policy::decided_after_work(sign.map(|sign| product_sign(sign, weight_sign)))
    }

    /// Evaluate in the retained coefficient field at the given real parameter and query the
    /// strict counterpart of the supplied policy. Failed field evaluation is reported as a
    /// topology error. An unresolved field sign retains its classification.
    pub(super) fn polynomial_sign_at_real(
        &self,
        polynomial: &[RecursiveQuadraticValue],
        target_parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(
            Classification::from(self.polynomial_value_at_real(polynomial, target_parameter)),
            Ok
        )
        .sign(&policy.strict_counterpart())
    }

    /// Signs the authored unsquared line/parallel equation at one represented
    /// target parameter.  The target-speed root is appended to the existing
    /// recursive coefficient tower directly; no target axis, global norm, or
    /// endpoint-box reconstruction is needed for monotone-root refinement.
    pub(super) fn incidence_sign_at_real(
        &self,
        target_parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let rational = decided!(
            Classification::from(
                self.polynomial_value_at_real(&self.incidence.rational, target_parameter)
            ),
            Ok
        );
        let radical = decided!(
            Classification::from(
                self.polynomial_value_at_real(&self.incidence.radical, target_parameter)
            ),
            Ok
        );
        if radical.is_structurally_zero() {
            return rational.sign(policy);
        }
        let speed_squared = decided!(
            Classification::from(
                self.polynomial_value_at_real(&self.incidence.speed_squared, target_parameter)
            ),
            Ok
        );
        match speed_squared.sign(policy)? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Zero) => {
                return rational.sign(policy);
            }
            Classification::Decided(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "a recursive chord/parallel exact speed squared was negative".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        RecursiveQuadraticValue::affine_positive_root_sign(
            &rational,
            &radical,
            &speed_squared,
            None,
            None,
            policy,
        )
    }

    /// Recover the native root for a monotone incidence with strictly opposite endpoint
    /// signs. Isolate candidates on the unit domain, then compare them to the bracket. A
    /// sole strictly interior candidate suffices. Otherwise replay the positive-speed
    /// incidence on bracketed candidates. Multiple confirmed roots are a topology error.
    /// A refused comparison or sheet evaluation ends candidate selection.
    pub(super) fn select_incidence_parameter_in_strict_interval(
        &self,
        lower: &Real,
        upper: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        use crate::policy::{classification_after_work, decided_after_work};
        policy.strict_predicate_pass(|| {
            decided!(decided_after_work(()), Ok);
            let projection = decided!(Classification::from(self.incidence_projection()), Ok);
            let candidates = match classification_after_work(self.projected_parameters(
                projection,
                SelectedThirdAxisDomain2::Finite(&CurveParameterRange2::unit()),
                policy,
            )?) {
                Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(
                    candidates,
                )) => candidates,
                Classification::Decided(
                    BezierAlgebraicFiberProjection2::IdenticallyZero
                    | BezierAlgebraicFiberProjection2::Degenerate,
                ) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let strict = policy;
            let lower = BezierParameter2::Exact(lower.clone());
            let upper = BezierParameter2::Exact(upper.clone());
            let mut selected = None;
            let mut uncertainty = None;
            let mut bracketed = Vec::new();
            let mut strictly_inside = 0_usize;
            for candidate in candidates {
                let after_lower = candidate.cmp_by_refinement_with_policy(&lower, strict)?;
                if let Classification::Uncertain(reason) = after_lower
                    && reason.is_resource_failure()
                {
                    return Ok(Classification::Uncertain(reason));
                }
                let before_upper = candidate.cmp_by_refinement_with_policy(&upper, strict)?;
                if let Classification::Uncertain(reason) = before_upper
                    && reason.is_resource_failure()
                {
                    return Ok(Classification::Uncertain(reason));
                }
                match (after_lower, before_upper) {
                    (
                        Classification::Decided(
                            after @ (std::cmp::Ordering::Equal | std::cmp::Ordering::Greater),
                        ),
                        Classification::Decided(
                            before @ (std::cmp::Ordering::Equal | std::cmp::Ordering::Less),
                        ),
                    ) => {
                        if after == std::cmp::Ordering::Greater
                            && before == std::cmp::Ordering::Less
                        {
                            strictly_inside += 1;
                        }
                        bracketed.push(candidate);
                    }
                    (Classification::Decided(_), Classification::Decided(_)) => {}
                    (Classification::Uncertain(reason), _)
                    | (_, Classification::Uncertain(reason)) => {
                        uncertainty = Some(reason);
                    }
                }
            }
            // The bracket's strict opposite endpoint signs place one root of
            // the monotone incidence strictly inside it, and the projection
            // contains every incidence root. A sole projected candidate
            // strictly inside is therefore that root, without the exact zero
            // test of the radical incidence at an algebraic candidate.
            if uncertainty.is_none() && strictly_inside == 1 && bracketed.len() == 1 {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-monotone-promotion",
                    "sole-projected-candidate",
                );
                return Ok(Classification::Decided(
                    bracketed.pop().expect("one bracketed candidate"),
                ));
            }
            for candidate in bracketed {
                let evaluation =
                    match classification_after_work(self.candidate_evaluation(&candidate, strict)?)
                    {
                        Classification::Decided(Some(evaluation)) => evaluation,
                        Classification::Decided(None) => continue,
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(reason) => {
                            uncertainty = Some(reason);
                            continue;
                        }
                    };
                match classification_after_work(self.expression_sign(
                    &self.incidence,
                    &evaluation,
                    strict,
                )?) {
                    Classification::Decided(RealSign::Zero) => {
                        if selected.is_some() {
                            return Err(CurveError::Topology(
                                "one monotone recursive bracket selected multiple projected roots"
                                    .into(),
                            ));
                        }
                        selected = Some(candidate);
                    }
                    Classification::Decided(RealSign::Negative | RealSign::Positive) => {}
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(reason) => uncertainty = Some(reason),
                }
            }
            Ok(match selected {
                Some(parameter) => Classification::Decided(parameter),
                None => {
                    Classification::Uncertain(uncertainty.unwrap_or(UncertaintyReason::Boundary))
                }
            })
        })
    }
}

impl BezierRecursiveProjectiveChordRationalSystem2 {
    /// Isolate incidence roots in the finite source range. Divide out certified
    /// unit endpoints and a representable, distinct caller-owned contact before
    /// isolation. Reinsert each certified endpoint once. Factoring invalidates
    /// the original polynomial's crossing bracket.
    pub(super) fn parameters(
        &self,
        range: &CurveParameterRange2,
        crossing: Option<BezierRecursiveQuadraticUnitCrossing2>,
        endpoint_roots: [bool; 2],
        excluded_contact: Option<&CurveParameter2>,
        policy: &CurveContext,
    ) -> CurveResult<
        Classification<(
            Vec<CurveParameter2>,
            Option<BezierRecursiveQuadraticUnitCrossing2>,
        )>,
    > {
        use crate::policy::{
            classification_after_work, optional_predicate, optional_specialization,
        };
        decided!(classification_after_work(Classification::Decided(())), Ok);
        let mut coefficients = self.incidence.clone();
        let mut field = RecursiveQuadraticOrderedFieldContext {
            field: self.field.clone(),
            policy: policy.strict_counterpart(),
        };
        let known_roots = endpoint_roots
            .into_iter()
            .enumerate()
            .filter(|&(_, certified)| certified)
            .map(|(index, _)| Real::from(index as i8))
            .collect::<Vec<_>>();
        let excluded_root = if let Some(contact) = excluded_contact
            && let Some(value) = decided!(
                optional_specialization(recursive_field_retained_parameter_value(
                    &self.field,
                    contact,
                    policy
                )?),
                Ok
            ) {
            policy.bounded_exact_predicate_pass(|| -> CurveResult<Classification<Option<_>>> {
                for root in &known_roots {
                    let endpoint = CurveParameter2::from(root.clone());
                    let order = contact.cmp_by_refinement(&endpoint, policy)?;
                    if !matches!(
                        decided!(optional_predicate(order), Ok),
                        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Greater)
                    ) {
                        return Ok(Classification::Decided(None));
                    }
                }
                Ok(Classification::Decided(Some(value)))
            })?
        } else {
            Classification::Decided(None)
        };
        let excluded_root = decided!(classification_after_work(excluded_root), Ok);
        let mut known_roots = decided!(
            Classification::from(crate::storage::collect_proof(
                known_roots
                    .into_iter()
                    .map(|root| self.field.constant(root))
            )),
            Ok
        );
        if let Some(root) = excluded_root {
            known_roots.push(root);
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-rational-kernel",
                "retained-contact-factor",
            );
        }
        let crossing = if known_roots.is_empty() {
            crossing
        } else {
            None
        };
        for root in &known_roots {
            // Endpoint sides and the already-owned adjacent contact prove
            // these distinct factors. Keep that incidence instead of asking
            // reconstructed roots to rediscover their scalar equalities.
            coefficients = match hypersolve::ordered_field_polynomial_linear_quotient(
                &coefficients,
                root,
                &mut field,
            ) {
                Ok(coefficients) => coefficients,
                Err(RecursiveQuadraticOrderedFieldError::Context(error)) => return Err(error),
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason)) => {
                    return Ok(classification_after_work(Classification::Uncertain(reason)));
                }
            };
        }
        match classification_after_work(recursive_projective_polynomial_parameters_with_crossing(
            &self.field,
            coefficients,
            crossing.clone(),
            SelectedThirdAxisDomain2::Finite(range),
            policy,
        )?) {
            Classification::Decided(mut parameters) => {
                for (index, certified) in endpoint_roots.into_iter().enumerate() {
                    if !certified {
                        continue;
                    }
                    let endpoint =
                        CurveParameter2::from(BezierParameter2::Exact(Real::from(index as i8)));
                    let mut repeated = false;
                    for parameter in &parameters {
                        match classification_after_work(
                            parameter.same_value(&endpoint, &field.policy)?,
                        ) {
                            Classification::Decided(true) => repeated = true,
                            Classification::Decided(false) => {}
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    if !repeated {
                        if index == 0 {
                            parameters.insert(0, endpoint);
                        } else {
                            parameters.push(endpoint);
                        }
                    }
                }
                Ok(classification_after_work(Classification::Decided((
                    parameters, crossing,
                ))))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Compares a retained unit-domain contact to one chord endpoint without
    /// adjoining the contact's quadratic generator to the endpoint field.
    /// A common-sign rational subcurve is contained by its exact homogeneous
    /// Bernstein hull. Disjoint hull/endpoint intervals are authoritative;
    /// overlapping intervals deliberately decline to the complete recursive
    /// projective predicate. A storage refusal or exhausted work scope stops
    /// clipping before an order or fallback can be published.
    pub(super) fn parameter_hull_axis_order(
        &self,
        source: &RationalBezier2,
        parameter: &CurveParameter2,
        endpoint: &BezierRecursiveQuadraticProjectivePoint2,
        axis: Axis2,
    ) -> CurveResult<Classification<Option<std::cmp::Ordering>>> {
        use crate::policy::{classification_after_work, optional_predicate};
        let candidate =
            classification_after_work(Classification::Decided(parameter.as_recursive_projective()));
        let Some(parameter) = decided!(candidate, Ok) else {
            return Ok(Classification::Decided(None));
        };
        let (lower, upper) = parameter.isolating_bounds();
        let strict = &CurveContext::STRICT;
        let restricted = source.subcurve_between_exact_with_policy(lower, upper, strict)?;
        let Some(source) = decided!(optional_predicate(restricted), Ok) else {
            return Ok(Classification::Decided(None));
        };
        let Some(source_bounds) =
            decided!(optional_predicate(source.certified_bounds_classified()), Ok)
        else {
            return Ok(Classification::Decided(None));
        };
        let source_interval = real_interval_from_axis(&source_bounds, axis);
        let endpoint_numerator = match axis {
            Axis2::X => &endpoint.x,
            Axis2::Y => &endpoint.y,
        };
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128] {
            let endpoint_interval = endpoint_numerator
                .interval(refinement_steps, None)
                .and_then(|numerator| {
                    numerator
                        .divide(&endpoint.denominator.interval(refinement_steps, None)?)
                        .ok_or(UncertaintyReason::Unsupported)
                });
            let Some(endpoint_interval) = decided!(optional_enclosure(endpoint_interval), Ok)
            else {
                continue;
            };
            if compare_reals(&source_interval.upper, &endpoint_interval.lower, strict)
                == Some(std::cmp::Ordering::Less)
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-axis-order",
                    "source-parameter-hull",
                );
                return Ok(classification_after_work(Classification::Decided(Some(
                    std::cmp::Ordering::Less,
                ))));
            }
            if compare_reals(&endpoint_interval.upper, &source_interval.lower, strict)
                == Some(std::cmp::Ordering::Less)
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-axis-order",
                    "source-parameter-hull",
                );
                return Ok(classification_after_work(Classification::Decided(Some(
                    std::cmp::Ordering::Greater,
                ))));
            }
        }
        Ok(classification_after_work(Classification::Decided(None)))
    }

    /// Compares a direct quadratic-incidence contact to an endpoint when the
    /// target coordinate is affine in its native parameter.  Rather than
    /// adjoining the contact radical, this orders the unique incidence root
    /// against the affine coordinate preimage in the original endpoint field.
    /// Every sign used here is either structural or interval-separated; a
    /// missing certificate gives `Unsupported` so the caller can try the general
    /// projective path. Propagate stopped work and refused coefficient storage.
    pub(super) fn affine_parameter_axis_order(
        &self,
        endpoint: &BezierRecursiveQuadraticProjectivePoint2,
        axis: Axis2,
        crossing: &BezierRecursiveQuadraticUnitCrossing2,
    ) -> Result<std::cmp::Ordering, UncertaintyReason> {
        let weight_sign = self
            .source_weight_sign
            .ok_or(UncertaintyReason::Unsupported)?;
        let endpoint_coordinate = match axis {
            Axis2::X => &endpoint.x,
            Axis2::Y => &endpoint.y,
        };
        let target_coordinate = match axis {
            Axis2::X => &self.source_x,
            Axis2::Y => &self.source_y,
        };
        let mut difference = recursive_quadratic_polynomial_combine(
            &recursive_quadratic_polynomial_scale(target_coordinate, &endpoint.denominator)?,
            &recursive_quadratic_polynomial_scale(&self.source_weight, endpoint_coordinate)?,
            true,
        )?;
        while difference
            .last()
            .is_some_and(RecursiveQuadraticValue::is_structurally_zero)
        {
            difference.pop();
        }
        let quick_sign = |value: &RecursiveQuadraticValue| {
            if value.is_structurally_zero() {
                Ok(RealSign::Zero)
            } else {
                match value.bounded_interval_sign(0..=512) {
                    Classification::Decided(sign) => sign.ok_or(UncertaintyReason::Unsupported),
                    Classification::Uncertain(reason) => Err(reason),
                }
            }
        };
        let coordinate_sign = match difference.as_slice() {
            [] => RealSign::Zero,
            [constant] => quick_sign(constant)?,
            [constant, linear] => {
                let linear_sign = quick_sign(linear)?;
                if linear_sign == RealSign::Zero {
                    quick_sign(constant)?
                } else {
                    let start_sign = quick_sign(constant)?;
                    let end_value = constant.add(linear)?;
                    let end_sign = quick_sign(&end_value)?;
                    match (start_sign, end_sign) {
                        (RealSign::Zero, _) => linear_sign,
                        (_, RealSign::Zero) => product_sign(linear_sign, RealSign::Negative),
                        (start, end) if start == end => start,
                        (RealSign::Positive, RealSign::Negative)
                        | (RealSign::Negative, RealSign::Positive) => {
                            let (numerator, denominator) = if linear_sign == RealSign::Positive {
                                (constant.scale(&Real::from(-1_i8))?, linear.clone())
                            } else {
                                (constant.clone(), linear.scale(&Real::from(-1_i8))?)
                            };
                            let preimage = RecursiveQuadraticProjectiveScalar {
                                numerator,
                                denominator,
                            };
                            // At the affine preimage the selected-axis
                            // difference from `endpoint` is exactly zero. The
                            // authored line incidence consequently reduces to
                            // the perpendicular difference times the already-
                            // certified chord-axis direction, preserving
                            // correlation without expanding the full recursive
                            // cross product.
                            let (perpendicular_coordinate, endpoint_perpendicular) = match axis {
                                Axis2::X => (&self.source_y, &endpoint.y),
                                Axis2::Y => (&self.source_x, &endpoint.x),
                            };
                            let perpendicular_difference = recursive_quadratic_polynomial_combine(
                                &recursive_quadratic_polynomial_scale(
                                    perpendicular_coordinate,
                                    &endpoint.denominator,
                                )?,
                                &recursive_quadratic_polynomial_scale(
                                    &self.source_weight,
                                    endpoint_perpendicular,
                                )?,
                                true,
                            )?;
                            let perpendicular_sign =
                                quick_sign(&recursive_projective_polynomial_value(
                                    &perpendicular_difference,
                                    &preimage,
                                )?)?;
                            let incidence_sign = product_sign(
                                self.affine_preimage_incidence_factor_sign
                                    .ok_or(UncertaintyReason::Unsupported)?,
                                perpendicular_sign,
                            );
                            let root_minus_preimage_sign = if incidence_sign == RealSign::Zero {
                                RealSign::Zero
                            } else if incidence_sign == crossing.start_sign {
                                RealSign::Positive
                            } else if incidence_sign == crossing.end_sign {
                                RealSign::Negative
                            } else {
                                return Err(UncertaintyReason::Unsupported);
                            };
                            product_sign(linear_sign, root_minus_preimage_sign)
                        }
                        _ => return Err(UncertaintyReason::Unsupported),
                    }
                }
            }
            _ => return Err(UncertaintyReason::Unsupported),
        };
        let affine_sign = product_sign(coordinate_sign, weight_sign);
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-projective-axis-order",
            "affine-preimage",
        );
        Ok(match affine_sign {
            RealSign::Negative => std::cmp::Ordering::Less,
            RealSign::Zero => std::cmp::Ordering::Equal,
            RealSign::Positive => std::cmp::Ordering::Greater,
        })
    }
}

impl BezierRecursiveProjectiveParameter2 {
    /// Borrow the retained affine point expression when it identifies this selected scalar.
    pub(crate) fn affine_form_source(&self) -> Option<&crate::CurvePointAffineForm2> {
        match self.data.identity.as_deref() {
            Some(BezierRecursiveProjectiveParameterIdentity2::AffineForm(form)) => Some(form),
            _ => None,
        }
    }

    /// Attach a canonical source expression while sharing the existing authority
    /// and projection cache and retaining the current isolator, branch and policy.
    pub(super) fn with_affine_form_identity(self, form: crate::CurvePointAffineForm2) -> Self {
        let form = super::affine_form::canonical_affine_form_definition(form);
        Self {
            data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                authority: self.data.authority.clone(),
                projection: self.data.projection.clone(),
                lower: self.data.lower.clone(),
                upper: self.data.upper.clone(),
                refinement_steps: self.data.refinement_steps,
                identity: Some(Arc::new(
                    BezierRecursiveProjectiveParameterIdentity2::AffineForm(form),
                )),
                line_branch: self.data.line_branch,
                policy: self.data.policy,
            }),
        }
    }
    /// Borrow a stored field numerator and denominator when the selected value uses that representation.
    pub(super) fn projective_scalar(&self) -> Option<&RecursiveQuadraticProjectiveScalar> {
        match &self.data.authority {
            BezierRecursiveProjectiveParameterAuthority2::Projective(scalar) => Some(scalar),
            BezierRecursiveProjectiveParameterAuthority2::Monotone(_)
            | BezierRecursiveProjectiveParameterAuthority2::Polynomial { .. } => None,
        }
    }

    /// Borrow the monotone incidence bracket and its parameter map when available.
    pub(super) fn monotone_authority(&self) -> Option<&BezierRecursiveMonotoneParameter2> {
        match &self.data.authority {
            BezierRecursiveProjectiveParameterAuthority2::Projective(_)
            | BezierRecursiveProjectiveParameterAuthority2::Polynomial { .. } => None,
            BezierRecursiveProjectiveParameterAuthority2::Monotone(authority) => Some(authority),
        }
    }

    /// Borrow the shared defining polynomial for a root selected by a local isolator.
    pub(super) fn polynomial_authority(
        &self,
    ) -> Option<&Arc<BezierRecursivePolynomialParameterAuthority2>> {
        match &self.data.authority {
            BezierRecursiveProjectiveParameterAuthority2::Polynomial { authority, .. } => {
                Some(authority)
            }
            BezierRecursiveProjectiveParameterAuthority2::Projective(_)
            | BezierRecursiveProjectiveParameterAuthority2::Monotone(_) => None,
        }
    }

    /// Read or prove the strict-policy sign of the defining polynomial at the
    /// selected bracket endpoint (zero for lower, one for upper). The caller supplies
    /// a polynomial authority. Only a decided sign is cached.
    pub(super) fn polynomial_endpoint_sign(
        &self,
        endpoint: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let BezierRecursiveProjectiveParameterAuthority2::Polynomial {
            authority,
            endpoint_signs,
        } = &self.data.authority
        else {
            unreachable!("a local polynomial endpoint retains its defining authority")
        };
        if let Some(sign) = endpoint_signs[endpoint].get() {
            return Ok(Classification::Decided(*sign));
        }
        let value = [&self.data.lower, &self.data.upper][endpoint];
        let result =
            policy.strict_predicate_pass(|| authority.defining_sign_at_real(value, policy))?;
        if let Classification::Decided(sign) = result {
            let _ = endpoint_signs[endpoint].set(sign);
        }
        Ok(result)
    }

    /// Certify identity from a shared defining authority and nested isolators.
    /// Independent authorities or an unproved containment decline this shortcut.
    pub(super) fn shares_polynomial_root(&self, other: &Self) -> bool {
        let (Some(first), Some(second)) =
            (self.polynomial_authority(), other.polynomial_authority())
        else {
            return false;
        };
        if !Arc::ptr_eq(first, second) {
            return false;
        }
        let contains = |outer: &Self, inner: &Self| {
            matches!(
                compare_reals(&outer.data.lower, &inner.data.lower, &CurveContext::STRICT,),
                Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
            ) && matches!(
                compare_reals(&inner.data.upper, &outer.data.upper, &CurveContext::STRICT,),
                Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
            )
        };
        contains(self, other) || contains(other, self)
    }

    /// Retain a caller-certified monotone incidence interval with its original
    /// chord, parallel and identity parameter map. Require strictly ordered bounds
    /// and opposite nonzero endpoint signs before allocating the shared refinement state.
    pub(super) fn new_monotone(
        system: Arc<BezierRecursiveProjectiveChordParallelSystem2>,
        side_chord: BezierAlgebraicChord2,
        side_parallel: BezierParallel2,
        source_lower: Real,
        source_upper: Real,
        source_lower_sign: RealSign,
        source_upper_sign: RealSign,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        if !strict_signs_are_opposite(Some(source_lower_sign), Some(source_upper_sign)) {
            return Err(CurveError::Topology(
                "a retained monotone root requires opposite strict endpoint signs".into(),
            ));
        }
        if compare_reals(&source_lower, &source_upper, &CurveContext::STRICT)
            != Some(std::cmp::Ordering::Less)
        {
            return Err(CurveError::InvalidBezierRange);
        }
        let refinement_cache = Arc::new(Mutex::new(BezierRecursiveMonotoneRefinementCache2 {
            source_lower: source_lower.clone(),
            source_upper: source_upper.clone(),
            source_lower_sign,
            source_upper_sign,
            steps: 0,
            interval_system: None,
            interval_system_attempted: false,
        }));
        let authority = BezierRecursiveMonotoneParameter2 {
            system,
            side_chord,
            side_parallel,
            source_lower: source_lower.clone(),
            source_upper: source_upper.clone(),
            source_lower_sign,
            source_upper_sign,
            source_refinement_steps: 0,
            refinement_cache,
            map_numerator: [Real::zero(), Real::one()],
            map_denominator: [Real::one(), Real::zero()],
        };
        Ok(Classification::Decided(Self {
            data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                projection: Arc::default(),
                authority: BezierRecursiveProjectiveParameterAuthority2::Monotone(authority),
                lower: source_lower,
                upper: source_upper,
                refinement_steps: 0,
                identity: None,
                line_branch: 0,
                policy: policy.retained_object_policy(),
            }),
        }))
    }

    /// Enclose the mapped monotone root using its current source refinement.
    /// An unresolved image bound returns sign uncertainty.
    pub(super) fn from_mapped_monotone(
        authority: BezierRecursiveMonotoneParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let Some((lower, upper)) = authority.mapped_bounds()? else {
            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
        };
        let refinement_steps = authority.source_refinement_steps;
        Ok(Classification::Decided(Self {
            data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                projection: Arc::default(),
                authority: BezierRecursiveProjectiveParameterAuthority2::Monotone(authority),
                lower,
                upper,
                refinement_steps,
                identity: None,
                line_branch: 0,
                policy: policy.retained_object_policy(),
            }),
        }))
    }

    /// Retain a projective scalar with a freshly computed enclosing interval.
    pub(super) fn new(
        scalar: RecursiveQuadraticProjectiveScalar,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        Self::new_with_certified_bounds(scalar, None, policy)
    }

    /// Validate the scalar and attach the caller's proved enclosure when
    /// present. Otherwise refine until interval division succeeds. The
    /// parameter retains the construction policy and starts without a projection.
    pub(super) fn new_with_certified_bounds(
        scalar: RecursiveQuadraticProjectiveScalar,
        certified_bounds: Option<(Real, Real)>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(scalar.validate(policy)?, Ok);
        if let Some((lower, upper)) = certified_bounds {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-projective-parameter",
                "certified-unit-bounds",
            );
            return Ok(Classification::Decided(Self {
                data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                    projection: Arc::default(),
                    authority: BezierRecursiveProjectiveParameterAuthority2::Projective(scalar),
                    lower,
                    upper,
                    refinement_steps: 0,
                    identity: None,
                    line_branch: 0,
                    policy: policy.retained_object_policy(),
                }),
            }));
        }
        let mut refinement_steps = 0_usize;
        loop {
            if let Some(interval) =
                decided!(optional_enclosure(scalar.interval(refinement_steps)), Ok)
            {
                return Ok(Classification::Decided(Self {
                    data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                        projection: Arc::default(),
                        authority: BezierRecursiveProjectiveParameterAuthority2::Projective(scalar),
                        lower: interval.lower,
                        upper: interval.upper,
                        refinement_steps,
                        identity: None,
                        line_branch: 0,
                        policy: policy.retained_object_policy(),
                    }),
                }));
            }
            refinement_steps = refinement_steps
                .checked_mul(2)
                .and_then(|steps| steps.checked_add(1))
                .ok_or_else(|| {
                    CurveError::Topology(
                        "recursive projective parameter refinement overflow".into(),
                    )
                })?;
        }
    }

    /// Check whether this request may use the retained construction policy.
    /// Consumers of qualified evidence also need to record that dependency.
    pub(super) fn validate_policy(&self, policy: &CurveContext) -> CurveResult<()> {
        policy.validate_retained_policy(self.data.policy)
    }

    /// Attach the caller's line-parameter identity and signed branch to this selection.
    /// Preserve the isolator, projection, authority and policy receipt. The constructing
    /// contact kernel establishes the line and branch correspondence.
    pub(super) fn with_line_identity(
        self,
        line_identity: Arc<BezierRecursiveLineParameterIdentity2>,
        line_branch: i8,
    ) -> Self {
        Self {
            data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                projection: self.data.projection.clone(),
                authority: self.data.authority.clone(),
                lower: self.data.lower.clone(),
                upper: self.data.upper.clone(),
                refinement_steps: self.data.refinement_steps,
                identity: Some(Arc::new(BezierRecursiveProjectiveParameterIdentity2::Line(
                    (*line_identity).clone(),
                ))),
                line_branch,
                policy: self.data.policy,
            }),
        }
    }

    /// Record the chord, rational curve, tangent-cross sign and location established by the
    /// contact kernel. Replace the previous identity and clear the line branch while
    /// retaining the parameter authority and its projection.
    pub(crate) fn with_chord_rational_tangent_identity(
        self,
        chord: BezierAlgebraicChord2,
        source: RationalBezier2,
        tangent_cross_sign: RealSign,
        chord_location: BezierRecursiveChordContactLocation2,
    ) -> Self {
        Self {
            data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                projection: self.data.projection.clone(),
                authority: self.data.authority.clone(),
                lower: self.data.lower.clone(),
                upper: self.data.upper.clone(),
                refinement_steps: self.data.refinement_steps,
                identity: Some(Arc::new(
                    BezierRecursiveProjectiveParameterIdentity2::ChordRationalTangent(
                        BezierRecursiveChordRationalTangentIdentity2 {
                            chord,
                            source,
                            tangent_cross_sign,
                            chord_location,
                        },
                    ),
                )),
                line_branch: 0,
                policy: self.data.policy,
            }),
        }
    }

    /// Replays the tangent orientation certified by the chord/rational
    /// intersection that authored this parameter. Split/reversed descendants
    /// of the same chord support and reversed target traversal are adjusted
    /// structurally; unrelated carriers deliberately decline the certificate.
    pub(super) fn chord_rational_tangent_cross_sign(
        &self,
        chord: &BezierAlgebraicChord2,
        source: &RationalBezier2,
        source_direction: RealSign,
        policy: &CurveContext,
    ) -> Option<CurveResult<Classification<RealSign>>> {
        if let Err(error) = self.validate_policy(policy) {
            return Some(Err(error));
        }
        let BezierRecursiveProjectiveParameterIdentity2::ChordRationalTangent(identity) =
            self.data.identity.as_deref()?
        else {
            return None;
        };
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
            eprintln!(
                "recursive tangent identity source={} direct-orientation={:?} radial-orientation={:?}",
                source == &identity.source,
                identity.chord.shared_tangent_orientation(chord),
                identity
                    .chord
                    .retained_radial_tangent_reversal_to(chord, policy),
            );
        }
        if source != &identity.source {
            return None;
        }
        let chord_reversed = match identity.chord.shared_tangent_orientation(chord) {
            Some(reversed) => reversed,
            None => match identity
                .chord
                .retained_radial_tangent_reversal_to(chord, policy)
            {
                Ok(Some(reversed)) => reversed,
                Ok(None) => return None,
                Err(error) => return Some(Err(error)),
            },
        };
        let mut sign = identity.tangent_cross_sign;
        if chord_reversed {
            sign = product_sign(sign, RealSign::Negative);
        }
        match source_direction {
            RealSign::Negative => sign = product_sign(sign, RealSign::Negative),
            RealSign::Positive => {}
            RealSign::Zero => {
                return Some(Err(CurveError::Topology(
                    "a retained rational tangent had zero traversal direction".into(),
                )));
            }
        }
        Some(Ok(Classification::Decided(sign)))
    }

    /// Carry a line contact's identity to its supplied image line by composing similarities
    /// in traversal order. Preserve the source frame, radial distance and branch. Other
    /// identity kinds reuse the original parameter handle.
    pub(crate) fn transported_line_identity(
        &self,
        line: LineSeg2,
        transform: &Similarity2,
    ) -> Self {
        let Some(BezierRecursiveProjectiveParameterIdentity2::Line(identity)) =
            self.data.identity.as_deref()
        else {
            return self.clone();
        };
        let transform = identity
            .transform
            .as_ref()
            .map_or_else(|| transform.clone(), |source| source.then(transform));
        Self {
            data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                projection: self.data.projection.clone(),
                authority: self.data.authority.clone(),
                lower: self.data.lower.clone(),
                upper: self.data.upper.clone(),
                refinement_steps: self.data.refinement_steps,
                identity: Some(Arc::new(BezierRecursiveProjectiveParameterIdentity2::Line(
                    BezierRecursiveLineParameterIdentity2 {
                        source_frame: identity.source_frame.clone(),
                        source_radial_distance: identity.source_radial_distance.clone(),
                        source_clockwise: identity.source_clockwise,
                        line,
                        transform: Some(transform),
                    },
                ))),
                line_branch: self.data.line_branch,
                policy: self.data.policy,
            }),
        }
    }

    /// Borrow the closed lower and upper bounds retained for this selection. Reading them
    /// performs no refinement. A point isolator has equal endpoints.
    pub(crate) fn isolating_bounds(&self) -> (&Real, &Real) {
        (&self.data.lower, &self.data.upper)
    }

    /// Evaluates `d^degree * polynomial(n / d)` in this scalar's retained
    /// recursive field. Callers may choose a degree above the polynomial's
    /// active degree to align several rational expressions to one homogeneous
    /// scale without constructing a global scalar image. A smaller degree or
    /// a missing scalar gives `Unsupported`. Return the first arithmetic failure.
    pub(super) fn homogeneous_polynomial_value(
        &self,
        coefficients: &[Real],
        degree: usize,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        if coefficients
            .iter()
            .skip(degree.saturating_add(1))
            .any(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
        {
            return Err(UncertaintyReason::Unsupported);
        }
        let scalar = self
            .projective_scalar()
            .ok_or(UncertaintyReason::Unsupported)?;
        let field = scalar.numerator.field();
        let mut value =
            field.constant(coefficients.get(degree).cloned().unwrap_or_else(Real::zero))?;
        let mut denominator_power = field.constant(Real::one())?;
        for index in (0..degree).rev() {
            denominator_power = denominator_power.multiply(&scalar.denominator)?;
            let coefficient =
                field.constant(coefficients.get(index).cloned().unwrap_or_else(Real::zero))?;
            value = value
                .multiply(&scalar.numerator)?
                .add(&coefficient.multiply(&denominator_power)?)?;
        }
        Ok(value)
    }

    /// Apply the affine chart t ↦ t + delta on the full parameter line under the supplied
    /// policy. The result carries the affine image's selection and failure conditions.
    pub(super) fn translated(
        &self,
        delta: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.affine_image_unbounded(&Real::one(), delta, policy)
    }

    /// Sign an ascending-power polynomial at the selected value. A projective
    /// formula uses homogeneous Horner evaluation with its positive denominator.
    /// A polynomial root evaluates in its defining field and a monotone contact
    /// uses the mapped source interval. Those two paths may promote when local
    /// evidence leaves the sign open. A refused coefficient lift stops
    /// the sign query before promotion.
    pub(crate) fn polynomial_sign(
        &self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.validate_policy(policy)?;
        decided!(crate::policy::decided_after_work(()), Ok);
        let Some(degree) = coefficients
            .iter()
            .rposition(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
        else {
            return Ok(Classification::Decided(RealSign::Zero));
        };
        if let Some(authority) = self.polynomial_authority() {
            let coefficients = decided!(
                recursive_quadratic_real_polynomial(&authority.field, coefficients.iter().cloned()),
                Ok
            );
            return authority.polynomial_sign_at_parameter(self, &coefficients, policy);
        }
        if let Some(authority) = self.monotone_authority() {
            return authority.mapped_polynomial_sign(coefficients, policy);
        }
        let value = decided!(
            Classification::from(self.homogeneous_polynomial_value(coefficients, degree)),
            Ok
        );
        value.sign(policy)
    }

    /// Decides whether a real polynomial vanishes at this parameter without
    /// signing it, when a polynomial authority's field can find the common
    /// divisor of the query and the defining relation. For a monotone
    /// contact, first pull the query back through its parameter map.
    /// An unavailable proof can return `None`. A refused query row
    /// preserves the resource failure for the caller.
    pub(crate) fn polynomial_vanishes(
        &self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<bool>>> {
        self.validate_policy(policy)?;
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(authority) = self.monotone_authority() {
            return authority.polynomial_vanishes(coefficients, policy);
        }
        let Some(authority) = self.polynomial_authority() else {
            return Ok(crate::policy::decided_after_work(None));
        };
        let coefficients = decided!(
            recursive_quadratic_real_polynomial(&authority.field, coefficients.iter().cloned()),
            Ok
        );
        authority.polynomial_vanishes_at_parameter(self, &coefficients, policy)
    }

    /// Signs a polynomial over retained recursive coefficients. Polynomial
    /// roots reuse their defining coefficient field; projective parameters
    /// also lift ancestor coefficients through homogeneous Horner evaluation.
    /// No coefficient projection or primitive element is formed.
    pub(super) fn recursive_polynomial_sign(
        &self,
        coefficients: &[RecursiveQuadraticValue],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.validate_policy(policy)?;
        decided!(crate::policy::decided_after_work(()), Ok);
        let Some(degree) = coefficients
            .iter()
            .rposition(|coefficient| !coefficient.is_structurally_zero())
        else {
            return Ok(Classification::Decided(RealSign::Zero));
        };
        match &self.data.authority {
            BezierRecursiveProjectiveParameterAuthority2::Polynomial { authority, .. } => {
                authority.polynomial_sign_at_parameter(self, &coefficients[..=degree], policy)
            }
            BezierRecursiveProjectiveParameterAuthority2::Projective(scalar) => {
                // Formula roots can adjoin a radical to their coefficient
                // field. The shared homogeneous evaluator lifts ancestor
                // coefficients into that extension as it evaluates them.
                let value = decided!(
                    Classification::from(recursive_projective_polynomial_value(
                        &coefficients[..=degree],
                        scalar
                    )),
                    Ok
                );
                value.sign(policy)
            }
            BezierRecursiveProjectiveParameterAuthority2::Monotone(_) => {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
        }
    }

    /// Signs a polynomial at this retained root after embedding foreign
    /// coefficients into a compatible recursive tower.
    ///
    /// For polynomial roots, try ancestor lifts and existing radical
    /// correspondences first. If the query needs additional selected axes,
    /// transport both coefficient rows over their union. The original
    /// isolator, endpoint signs and positive normalization select the same
    /// root in the enlarged coefficient field. No independent axis for
    /// the root is introduced. Refused work or row storage stops replay.
    /// Formula parameters require a compatible tower. A mixed query row
    /// without a common coefficient field can still be unsupported.
    pub(super) fn recursive_polynomial_sign_joined(
        &self,
        coefficients: &[RecursiveQuadraticValue],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.validate_policy(policy)?;
        decided!(crate::policy::decided_after_work(()), Ok);
        let Some(authority) = self.polynomial_authority() else {
            let local = self.recursive_polynomial_sign(coefficients, policy)?;
            if !matches!(
                local,
                Classification::Uncertain(UncertaintyReason::Unsupported)
            ) {
                return Ok(local);
            }
            let (Some(scalar), Some(first)) = (self.projective_scalar(), coefficients.first())
            else {
                return Ok(local);
            };
            let coefficient_field = first.field();
            if coefficients
                .iter()
                .any(|coefficient| !coefficient_field.same_field(&coefficient.field()))
            {
                return Ok(local);
            }
            let field = scalar.denominator.field();
            let Some((target_base, embeddings)) = decided!(
                optional_recursive_image(
                    coefficient_field.extension_embeddings_to_equivalent_tower(&field)
                ),
                Ok
            ) else {
                return Ok(local);
            };
            let Some(query) = decided!(
                optional_recursive_image(crate::storage::collect_proof(coefficients.iter().map(
                    |coefficient| {
                        coefficient
                            .rebased_to_equivalent_base(target_base.clone(), &embeddings)
                            .and_then(|coefficient| field.lift(&coefficient))
                    }
                ))),
                Ok
            ) else {
                return Ok(local);
            };
            // Equivalent base/tower replay keeps the selected sources and
            // positive radical sheets. The formula's positive denominator
            // makes homogeneous evaluation preserve the polynomial's sign.
            let Some(value) = decided!(
                optional_recursive_image(recursive_projective_polynomial_value(&query, scalar)),
                Ok
            ) else {
                return Ok(local);
            };
            return value.sign(policy);
        };
        let Some(first) = coefficients.first() else {
            return Ok(Classification::Decided(RealSign::Zero));
        };
        let coefficient_field = first.field();
        if coefficients
            .iter()
            .any(|coefficient| !coefficient_field.same_field(&coefficient.field()))
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }

        let sign_in_field = |field: RecursiveQuadraticField,
                             defining: Vec<RecursiveQuadraticValue>,
                             query: Vec<RecursiveQuadraticValue>|
         -> CurveResult<Classification<RealSign>> {
            let authority = Arc::new(decided!(
                BezierRecursivePolynomialParameterAuthority2::new(field, defining,),
                Ok
            ));
            let parameter = Self {
                data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                    projection: self.data.projection.clone(),
                    authority: BezierRecursiveProjectiveParameterAuthority2::Polynomial {
                        authority: authority.clone(),
                        // Exact field embedding and positive normalization
                        // preserve signs at these unchanged endpoints.
                        endpoint_signs: match &self.data.authority {
                            BezierRecursiveProjectiveParameterAuthority2::Polynomial {
                                endpoint_signs,
                                ..
                            } => endpoint_signs.clone(),
                            _ => unreachable!("field replay retains a local polynomial root"),
                        },
                    },
                    lower: self.data.lower.clone(),
                    upper: self.data.upper.clone(),
                    refinement_steps: self.data.refinement_steps,
                    identity: self.data.identity.clone(),
                    line_branch: self.data.line_branch,
                    policy: self.data.policy,
                }),
            };
            authority.polynomial_sign_at_parameter(&parameter, &query, policy)
        };

        if let Some(query) = decided!(
            optional_recursive_image(crate::storage::collect_proof(
                coefficients
                    .iter()
                    .map(|coefficient| authority.field.lift(coefficient))
            )),
            Ok
        ) {
            return authority.polynomial_sign_at_parameter(self, &query, policy);
        }
        if let Some(defining) = decided!(
            optional_recursive_image(crate::storage::collect_proof(
                authority
                    .coefficients
                    .iter()
                    .map(|coefficient| coefficient_field.lift(coefficient))
            )),
            Ok
        ) {
            return sign_in_field(coefficient_field, defining, coefficients.to_vec());
        }
        if let Some((target_base, embeddings)) = decided!(
            optional_recursive_image(
                coefficient_field.extension_embeddings_to_equivalent_tower(&authority.field)
            ),
            Ok
        ) && let Some(query) = decided!(
            optional_recursive_image(crate::storage::collect_proof(coefficients.iter().map(
                |coefficient| {
                    coefficient
                        .rebased_to_equivalent_base(target_base.clone(), &embeddings)
                        .and_then(|coefficient| authority.field.lift(&coefficient))
                }
            ))),
            Ok
        ) {
            return authority.polynomial_sign_at_parameter(self, &query, policy);
        }
        let (joined, query) = match authority.field.joined_with(&coefficient_field, policy)? {
            Classification::Decided(Some((joined, embeddings))) => {
                let Some(query) = decided!(
                    optional_recursive_image(crate::storage::collect_proof(
                        coefficients
                            .iter()
                            .map(|coefficient| joined.embed_value(coefficient, &embeddings))
                    )),
                    Ok
                ) else {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                };
                (joined, query)
            }
            Classification::Decided(None) => {
                // Different base allocations or polynomial-valued speed
                // generators do not make the selected coefficient roots
                // independent. Replay them over the existing source tuple.
                let (source_base, _) = coefficient_field.base_and_extension_path();
                let (target_base, _) = authority.field.base_and_extension_path();
                let Some(axes) = decided!(recursive_existing_axes(&source_base, &target_base), Ok)
                else {
                    // At least one query axis is absent. Let the selected-field
                    // join transport both towers, including their speed radicals.
                    use crate::selected_field as field;
                    let (defining, query) = decided!(
                        field::finish(|| {
                            let root = field::Field::from_recursive(authority.field.clone());
                            let foreign = field::Field::from_recursive(coefficient_field);
                            let join = field::decided(root.joined_with(&foreign, policy)?)?;
                            let embed = |row: &[RecursiveQuadraticValue]| {
                                field::decided(crate::storage::collect_exact(
                                    row.iter()
                                        .map(|coefficient| join.embed_recursive(coefficient)),
                                )?)
                            };
                            Ok((embed(&authority.coefficients)?, embed(coefficients)?))
                        })?,
                        Ok
                    );
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "recursive-polynomial-sign",
                        "joined-source-rows",
                    );
                    // The query was checked nonempty before choosing its field.
                    return sign_in_field(query[0].field(), defining, query);
                };
                let (joined, embedding) = match recursive_embed_foreign_field(
                    &coefficient_field,
                    axes,
                    authority.field.clone(),
                    policy,
                )? {
                    Classification::Decided(Some(joined)) => joined,
                    Classification::Decided(None) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                let query = decided!(
                    crate::storage::collect_exact(
                        coefficients
                            .iter()
                            .map(|coefficient| embedding.value(coefficient, &joined))
                    )
                    .unwrap_or_else(Classification::Uncertain),
                    Ok
                );
                (joined, query)
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        if joined.same_field(&authority.field) {
            return authority.polynomial_sign_at_parameter(self, &query, policy);
        }
        let defining = decided!(
            crate::storage::collect_exact(
                authority
                    .coefficients
                    .iter()
                    .map(|coefficient| { joined.lift(coefficient) })
            )
            .unwrap_or_else(Classification::Uncertain),
            Ok
        );
        sign_in_field(joined, defining, query)
    }

    /// Request at least the stored refinement depth. A monotone contact refines
    /// its source before mapping the bounds. An isolated polynomial root keeps
    /// its field and endpoint signs. A projective formula intersects its new
    /// enclosure with the existing certified bounds where order is decidable.
    pub(crate) fn refined(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        let refinement_steps = refinement_steps.max(self.data.refinement_steps);
        if let Some(authority) = self.monotone_authority() {
            let additional = refinement_steps.saturating_sub(self.data.refinement_steps);
            let authority = decided!(authority.refined_by(additional, policy)?, Ok);
            let Some((lower, upper)) = authority.mapped_bounds()? else {
                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
            };
            let refinement_steps = authority.source_refinement_steps;
            return Ok(Classification::Decided(Self {
                data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                    projection: self.data.projection.clone(),
                    authority: BezierRecursiveProjectiveParameterAuthority2::Monotone(authority),
                    lower,
                    upper,
                    refinement_steps,
                    identity: self.data.identity.clone(),
                    line_branch: self.data.line_branch,
                    policy: self.data.policy,
                }),
            }));
        }
        if let Some(authority) = self.polynomial_authority() {
            return authority.refined_parameter(self, refinement_steps, policy);
        }
        let scalar = self
            .projective_scalar()
            .expect("a non-monotone recursive parameter owns a projective scalar");
        let Some(interval) = decided!(optional_enclosure(scalar.interval(refinement_steps)), Ok)
        else {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        };
        // The scalar's recursively projected interval may be coarser than
        // the construction-domain isolator retained on this parameter. A
        // refinement is an intersection, never a replacement: discarding a
        // certified unit/chord bracket can make deeper requests grow without
        // bound and defeats every exact enclosure consumer.
        let lower = if compare_reals(&interval.lower, &self.data.lower, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Greater)
        {
            interval.lower
        } else {
            self.data.lower.clone()
        };
        let upper = if compare_reals(&interval.upper, &self.data.upper, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Less)
        {
            interval.upper
        } else {
            self.data.upper.clone()
        };
        Ok(Classification::Decided(Self {
            data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                projection: self.data.projection.clone(),
                authority: self.data.authority.clone(),
                lower,
                upper,
                refinement_steps,
                identity: self.data.identity.clone(),
                line_branch: self.data.line_branch,
                policy: self.data.policy,
            }),
        }))
    }

    /// Compare the selected parameter with a scalar. Disjoint bounds suffice.
    /// Inside a polynomial isolator the defining sign selects a side. If
    /// membership is undecided, evaluate the difference at the selected root.
    pub(crate) fn order_to_real(
        &self,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        self.validate_policy(policy)?;
        decided!(policy.consume_retained_policy(self.data.policy), Ok);
        let upper_order = compare_reals(&self.data.upper, value, &CurveContext::STRICT);
        if upper_order == Some(std::cmp::Ordering::Less) {
            return Ok(Classification::Decided(std::cmp::Ordering::Less));
        }
        let lower_order = compare_reals(value, &self.data.lower, &CurveContext::STRICT);
        if lower_order == Some(std::cmp::Ordering::Less) {
            return Ok(Classification::Decided(std::cmp::Ordering::Greater));
        }
        match &self.data.authority {
            BezierRecursiveProjectiveParameterAuthority2::Projective(scalar) => {
                scalar.order_to_real(value, policy)
            }
            BezierRecursiveProjectiveParameterAuthority2::Monotone(authority) => {
                authority.order_to_real(value, policy)
            }
            BezierRecursiveProjectiveParameterAuthority2::Polynomial { authority, .. } => {
                if !in_selected_bracket(lower_order, upper_order) {
                    let sign = policy.strict_predicate_pass(|| {
                        self.polynomial_sign(&[-value, Real::one()], policy)
                    })?;
                    return Ok(sign.map(crate::classify::sign_order));
                }
                let sign = match if lower_order == Some(std::cmp::Ordering::Equal) {
                    self.polynomial_endpoint_sign(0, policy)
                } else if upper_order == Some(std::cmp::Ordering::Equal) {
                    self.polynomial_endpoint_sign(1, policy)
                } else {
                    authority.defining_sign_at_real(value, &policy.strict_counterpart())
                }? {
                    Classification::Decided(sign) => sign,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                if sign == RealSign::Zero {
                    return Ok(Classification::Decided(std::cmp::Ordering::Equal));
                }
                let lower_sign = decided!(self.polynomial_endpoint_sign(0, policy)?, Ok);
                Ok(Classification::Decided(if sign == lower_sign {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Less
                }))
            }
        }
    }

    /// Orders two retained scalars using only their native outward isolators.
    ///
    /// This is the bounded non-projecting authority for optional topology
    /// shortcuts: disjoint envelopes prove an exact order, shared construction
    /// storage proves equality, and any residual overlap remains explicit for
    /// the authoritative geometric equality predicate. In particular this
    /// helper never consumes APPROXIMATE_512's terminal equality decision.
    /// A denied scope blocks reuse of an existing identity or enclosure.
    pub(crate) fn cmp_by_native_refinement(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        use crate::policy::{classification_after_work, decided_after_work};
        self.validate_policy(policy)?;
        other.validate_policy(policy)?;
        decided!(decided_after_work(()), Ok);
        decided!(policy.consume_retained_policy(self.data.policy), Ok);
        decided!(policy.consume_retained_policy(other.data.policy), Ok);
        if self == other {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        if self.shares_polynomial_root(other) {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        if self.data.line_branch == other.data.line_branch
            && let (
                Some(BezierRecursiveProjectiveParameterIdentity2::Line(first)),
                Some(BezierRecursiveProjectiveParameterIdentity2::Line(second)),
            ) = (
                self.data.identity.as_deref(),
                other.data.identity.as_deref(),
            )
            && first.same_parameterization(second)
        {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        if let (Some(first), Some(second)) = (self.monotone_authority(), other.monotone_authority())
            && Arc::ptr_eq(&first.system, &second.system)
            && first.map_numerator == second.map_numerator
            && first.map_denominator == second.map_denominator
        {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32] {
            let first = decided!(
                classification_after_work(self.refined(refinement_steps, policy)?),
                Ok
            );
            let second = decided!(
                classification_after_work(other.refined(refinement_steps, policy)?),
                Ok
            );
            if compare_reals(&first.data.upper, &second.data.lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Less));
            }
            if compare_reals(&second.data.upper, &first.data.lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Greater));
            }
        }
        Ok(Classification::Uncertain(UncertaintyReason::Ordering))
    }

    /// Recognize the chord support and parallel retained by the monotone contact.
    /// This supplies incidence for that pair without solving the system again.
    pub(crate) fn certifies_monotone_chord_parallel_contact(
        &self,
        chord: &BezierAlgebraicChord2,
        parallel: &BezierParallel2,
    ) -> bool {
        let Some(authority) = self.monotone_authority() else {
            return false;
        };
        let chord_matches = authority.side_chord.shares_retained_support(chord);
        let parallel_matches = authority.side_parallel == *parallel;
        chord_matches && parallel_matches
    }

    /// Compare with a selected fiber using separated bounds, an available native
    /// root or a retained chart relation. If refinement leaves overlapping
    /// bounds, try strict algebraic projection and propagate the unresolved result.
    pub(crate) fn cmp_selected_fiber_parameter(
        &self,
        other: &BezierAlgebraicSelectedFiberParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        use std::cmp::Ordering;
        self.validate_policy(policy)?;
        other.validate_policy(policy)?;
        decided!(policy.consume_retained_policy(self.data.policy), Ok);
        decided!(
            policy.consume_retained_policy(other.data.authority.data.policy),
            Ok
        );
        let strict = policy.strict_counterpart();
        let separated = |lower: &Real, upper: &Real, other_lower: &Real, other_upper: &Real| {
            if compare_reals(upper, other_lower, &strict) == Some(Ordering::Less) {
                Some(Ordering::Less)
            } else if compare_reals(other_upper, lower, &strict) == Some(Ordering::Less) {
                Some(Ordering::Greater)
            } else {
                None
            }
        };
        if let Some(order) = separated(
            &self.data.lower,
            &self.data.upper,
            &other.root().lower,
            &other.root().upper,
        ) {
            return Ok(Classification::Decided(order));
        }
        if self.data.projection.parameter.get().is_none()
            && let Some(chart) = &self.data.projection.chart
            && chart.source.data.projection.parameter.get().is_some()
        {
            // Replaying an already-projected source through its retained
            // chart needs no new elimination and preserves coefficient-field
            // identity for the direct comparison below.
            let _ = self.promoted_bezier_parameter_complete(policy)?;
        }
        if let Some(native) = self.data.projection.parameter.get() {
            if let Some(other_native) = other.data.representations.bezier.get()
                && let Classification::Decided(order) = policy.strict_predicate_pass(|| {
                    native.cmp_by_refinement_with_policy(other_native, policy)
                })?
            {
                return Ok(Classification::Decided(order));
            }
            if let BezierParameter2::Algebraic(native) = native
                && native
                    .projective_map_from(&other.data.authority.data.retained_parameter)
                    .is_some()
                && let Classification::Decided(order) = policy.strict_predicate_pass(|| {
                    other.cmp_bezier_parameter(&BezierParameter2::Algebraic(native.clone()), policy)
                })?
            {
                // The prior projection already identifies an element of this
                // fiber's coefficient field. Reuse that linear predicate
                // before refining two enclosures of the same boundary root.
                return Ok(Classification::Decided(order.reverse()));
            }
        }
        for steps in [0, 2, 4, 8, 16, 32] {
            let Classification::Decided(first) = self.refined(steps, policy)? else {
                break;
            };
            let Classification::Decided(second) = other.refined(steps, policy)? else {
                break;
            };
            if let Some(order) = separated(
                &first.data.lower,
                &first.data.upper,
                &second.root().lower,
                &second.root().upper,
            ) {
                return Ok(Classification::Decided(order));
            }
            if first.data.lower == first.data.upper && second.root().lower == second.root().upper {
                if let Some(order) = compare_reals(&first.data.lower, &second.root().lower, &strict)
                {
                    return Ok(Classification::Decided(order));
                }
                break;
            }
        }
        policy.strict_predicate_pass(|| {
            let projected = self.promoted_bezier_parameter_complete(policy)?;
            if let Classification::Decided(native) = &projected
                && let Classification::Decided(order) =
                    other.cmp_bezier_parameter(native, policy)?
            {
                return Ok(Classification::Decided(order.reverse()));
            }
            match other.promoted_bezier_parameter_complete(policy)? {
                Classification::Decided(other_native) => match projected {
                    Classification::Decided(native) => {
                        native.cmp_by_refinement_with_policy(&other_native, policy)
                    }
                    Classification::Uncertain(_) => {
                        self.cmp_bezier_parameter(&other_native, policy)
                    }
                },
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            }
        })
    }

    /// Order two retained parameters. Shared selections, disjoint enclosures,
    /// projective differences and defining signs can settle overlapping roots
    /// locally. Remaining cases refine further and may require global projection.
    /// Work or storage refusal ends the search, even for an optional proof.
    pub(crate) fn cmp_by_refinement(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        use crate::policy::{
            classification_after_work, decided_after_work, optional_predicate,
            optional_specialization,
        };
        self.validate_policy(policy)?;
        other.validate_policy(policy)?;
        decided!(decided_after_work(()), Ok);
        decided!(policy.consume_retained_policy(self.data.policy), Ok);
        decided!(policy.consume_retained_policy(other.data.policy), Ok);
        if self == other {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        if self.shares_polynomial_root(other) {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        if self.data.line_branch == other.data.line_branch
            && let (
                Some(BezierRecursiveProjectiveParameterIdentity2::Line(first)),
                Some(BezierRecursiveProjectiveParameterIdentity2::Line(second)),
            ) = (
                self.data.identity.as_deref(),
                other.data.identity.as_deref(),
            )
            && first.same_parameterization(second)
        {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        if compare_reals(&self.data.upper, &other.data.lower, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Less)
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-projective-parameter-order",
                "stored-interval-separated",
            );
            return Ok(Classification::Decided(std::cmp::Ordering::Less));
        }
        if compare_reals(&other.data.upper, &self.data.lower, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Less)
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-projective-parameter-order",
                "stored-interval-separated",
            );
            return Ok(Classification::Decided(std::cmp::Ordering::Greater));
        }
        if let (Some(first), Some(second)) = (self.monotone_authority(), other.monotone_authority())
            && Arc::ptr_eq(&first.system, &second.system)
        {
            if first.map_numerator == second.map_numerator
                && first.map_denominator == second.map_denominator
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            let multiply_linear = |left: &[Real; 2], right: &[Real; 2]| {
                vec![
                    &left[0] * &right[0],
                    &left[0] * &right[1] + &left[1] * &right[0],
                    &left[1] * &right[1],
                ]
            };
            let first_product = multiply_linear(&first.map_numerator, &second.map_denominator);
            let second_product = multiply_linear(&second.map_numerator, &first.map_denominator);
            let difference = polynomial_subtract(&first_product, &second_product);
            return Ok(first
                .source_polynomial_sign(&difference, policy)?
                .map(|sign| match sign {
                    RealSign::Negative => std::cmp::Ordering::Less,
                    RealSign::Zero => std::cmp::Ordering::Equal,
                    RealSign::Positive => std::cmp::Ordering::Greater,
                }));
        }
        // Independent recursive fields usually name distinct parameters.  Use
        // their native outward isolators before constructing a joined field:
        // disjoint boxes are a complete exact order certificate, while an
        // overlap merely declines this fast path and preserves the symbolic
        // equality fallback below.
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32] {
            let first = decided!(
                optional_predicate(self.refined(refinement_steps, policy)?),
                Ok
            );
            let second = decided!(
                optional_predicate(other.refined(refinement_steps, policy)?),
                Ok
            );
            let (Some(first), Some(second)) = (first, second) else {
                break;
            };
            if compare_reals(&first.data.upper, &second.data.lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-parameter-order",
                    "refined-interval-separated",
                );
                return Ok(Classification::Decided(std::cmp::Ordering::Less));
            }
            if compare_reals(&second.data.upper, &first.data.lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-parameter-order",
                    "refined-interval-separated",
                );
                return Ok(Classification::Decided(std::cmp::Ordering::Greater));
            }
        }
        if let (Some(first), Some(second)) = (self.projective_scalar(), other.projective_scalar()) {
            // Each denominator is positive. Use the first available cross
            // difference, preserving the field and the order of the products.
            let local = first
                .numerator
                .multiply(&second.denominator)
                .and_then(|left| {
                    second
                        .numerator
                        .multiply(&first.denominator)
                        .and_then(|right| left.subtract(&right))
                });
            let difference = if let Some(local) = decided!(
                optional_recursive_image(decided!(decided_after_work(local), Ok)),
                Ok
            ) {
                Some(local)
            } else if let Some(joined) = decided!(
                classification_after_work(projective_scalar_joined_projective_difference(
                    first, second, policy
                )?),
                Ok
            ) {
                Some(joined)
            } else {
                decided!(
                    optional_specialization(projective_scalar_merged_projective_difference(
                        first, second, policy
                    )?),
                    Ok
                )
            };
            if let Some(difference) = difference {
                let sign = match decided!(optional_predicate(difference.sign(policy)?), Ok) {
                    Some(sign) => Classification::Decided(sign),
                    None => classification_after_work(
                        difference.sign_with_projected_zero_fallback(policy)?,
                    ),
                };
                return Ok(sign.map(crate::classify::sign_order));
            }
        }
        // Isolators that still overlap usually enclose equal values. One sign
        // of either defining polynomial at the other value decides the order
        // exactly, before deep bisection or global promotion. The bounded
        // pass keeps an expensive sign from replacing the refinement below.
        for (first, second, reversed) in [(self, other, false), (other, self, true)] {
            let proof = policy.bounded_exact_predicate_pass(|| {
                first.order_against_polynomial_root(second, policy)
            })?;
            if let Some(order) = decided!(proof, Ok) {
                return Ok(Classification::Decided(if reversed {
                    order.reverse()
                } else {
                    order
                }));
            }
        }
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            let first = decided!(
                classification_after_work(self.refined(refinement_steps, policy)?),
                Ok
            );
            let second = decided!(
                classification_after_work(other.refined(refinement_steps, policy)?),
                Ok
            );
            if compare_reals(&first.data.upper, &second.data.lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Less));
            }
            if compare_reals(&second.data.upper, &first.data.lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Greater));
            }
        }
        let first = decided!(
            policy.strict_predicate_pass(|| self.promoted_bezier_parameter_complete(policy))?,
            Ok
        );
        let second = decided!(
            policy.strict_predicate_pass(|| other.promoted_bezier_parameter_complete(policy))?,
            Ok
        );
        policy.strict_predicate_pass(|| first.cmp_by_refinement_with_policy(&second, policy))
    }

    /// Orders this value against a retained local polynomial root.
    ///
    /// `root`'s stored bracket `[a, b]` isolates the unique distinct root `q`
    /// of its defining polynomial `g`, with opposite nonzero signs `g(a)` and
    /// `g(b)`. So `g` has the sign of `g(a)` on `[a, q)` and of `g(b)` on
    /// `(q, b]`. Once this value is ordered strictly inside `(a, b)`, the sign
    /// of `g` here decides its order against `q`, and a zero proves equality.
    /// The sign is evaluated in this value's retained field, joined with
    /// `g`'s coefficient field where an existing tower join applies; neither
    /// value is projected to a global algebraic parameter. `None` means a
    /// precondition or a sign is unavailable and makes no claim about either
    /// value. A resource refusal remains an uncertain classification.
    pub(super) fn order_against_polynomial_root(
        &self,
        root: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<std::cmp::Ordering>>> {
        use crate::policy::{decided_after_work, optional_predicate};
        use std::cmp::Ordering;
        decided!(decided_after_work(()), Ok);
        let Some(authority) = root.polynomial_authority() else {
            return Ok(Classification::Decided(None));
        };
        let strict = policy.strict_counterpart();
        let decided_order = |value: &Real| -> CurveResult<Classification<Option<Ordering>>> {
            Ok(optional_predicate(self.order_to_real(value, policy)?))
        };
        if root.data.lower == root.data.upper {
            return decided_order(&root.data.lower);
        }
        let (Some(lower_sign), Some(upper_sign)) = (
            decided!(
                optional_predicate(root.polynomial_endpoint_sign(0, &strict)?),
                Ok
            ),
            decided!(
                optional_predicate(root.polynomial_endpoint_sign(1, &strict)?),
                Ok
            ),
        ) else {
            return Ok(Classification::Decided(None));
        };
        if !strict_signs_are_opposite(Some(lower_sign), Some(upper_sign)) {
            return Ok(Classification::Decided(None));
        }
        match decided!(decided_order(&root.data.lower)?, Ok) {
            Some(Ordering::Less | Ordering::Equal) => {
                return Ok(Classification::Decided(Some(Ordering::Less)));
            }
            Some(Ordering::Greater) => {}
            None => return Ok(Classification::Decided(None)),
        }
        match decided!(decided_order(&root.data.upper)?, Ok) {
            Some(Ordering::Greater | Ordering::Equal) => {
                return Ok(Classification::Decided(Some(Ordering::Greater)));
            }
            Some(Ordering::Less) => {}
            None => return Ok(Classification::Decided(None)),
        }
        let Some(sign) = decided!(
            optional_predicate(
                self.recursive_polynomial_sign_joined(&authority.coefficients, policy)?
            ),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-projective-parameter-order",
            "retained-polynomial-root-sign",
        );
        Ok(Classification::Decided(Some(if sign == RealSign::Zero {
            Ordering::Equal
        } else if sign == lower_sign {
            Ordering::Less
        } else {
            Ordering::Greater
        })))
    }

    /// Orders this singleton against an existing coefficient-field root.
    /// Exact endpoint comparisons can separate them even when their stored
    /// bounds overlap. Within the interval, the defining polynomial has one
    /// simple root, so its sign at the generator decides order and equality.
    /// A declined certificate makes no claim about either value.
    /// Work and storage refusals remain explicit even when the order is optional.
    pub(super) fn coefficient_root_order(
        &self,
        source: &AlgebraicRootRepresentation,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(RecursiveQuadraticValue, std::cmp::Ordering)>>> {
        use crate::policy::{decided_after_work, optional_predicate};
        self.validate_policy(policy)?;
        decided!(decided_after_work(()), Ok);
        let Some(authority) = self.polynomial_authority() else {
            return Ok(decided_after_work(None));
        };
        if !source.is_valid() {
            return Ok(decided_after_work(None));
        }
        let Some(root) = decided!(authority.field.retained_root_value(source), Ok) else {
            return Ok(decided_after_work(None));
        };
        let strict = policy.strict_counterpart();
        let lower_order = decided!(
            optional_predicate(represented_order_to_real(source, &self.data.lower, &strict)),
            Ok
        );
        let upper_order = decided!(
            optional_predicate(represented_order_to_real(source, &self.data.upper, &strict)),
            Ok
        );
        let order = if lower_order == Some(std::cmp::Ordering::Less) {
            std::cmp::Ordering::Greater
        } else if upper_order == Some(std::cmp::Ordering::Greater) {
            std::cmp::Ordering::Less
        } else if matches!(
            lower_order,
            Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Greater)
        ) && matches!(
            upper_order,
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) {
            let Some(value) = decided!(
                optional_recursive_image(
                    authority.value_at_field_element(&authority.coefficients, &root)
                ),
                Ok
            ) else {
                return Ok(decided_after_work(None));
            };
            let Some(sign) = decided!(optional_predicate(value.sign(&strict)?), Ok) else {
                return Ok(decided_after_work(None));
            };
            if sign == RealSign::Zero {
                std::cmp::Ordering::Equal
            } else {
                let Some(lower_sign) = decided!(
                    optional_predicate(self.polynomial_endpoint_sign(0, &strict)?),
                    Ok
                ) else {
                    return Ok(decided_after_work(None));
                };
                if sign == lower_sign {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Less
                }
            }
        } else {
            return Ok(decided_after_work(None));
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-parameter-comparison",
            if order == std::cmp::Ordering::Equal {
                "retained-generator-identity"
            } else {
                "retained-generator-order"
            },
        );
        Ok(decided_after_work(Some((root, order))))
    }

    /// Orders this value against a native algebraic root from the sign of
    /// the root's defining polynomial at this value, in this value's field.
    ///
    /// When the polynomial has nonzero values of opposite signs at the ends
    /// of the root's isolating interval, its single distinct root there has
    /// odd multiplicity and the polynomial changes sign exactly at it. For a
    /// value whose enclosure lies strictly inside that interval, the
    /// polynomial's sign then decides the order without promoting either
    /// value to a global algebraic parameter. `None` means the preconditions
    /// or a bounded sign are unavailable. A resource refusal blocks promotion.
    fn order_by_simple_root_sign(
        &self,
        root: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<std::cmp::Ordering>>> {
        let strict = CurveContext::STRICT;
        let (lower, upper) = (root.interval().start(), root.interval().end());
        if compare_reals(lower, &self.data.lower, &strict) != Some(std::cmp::Ordering::Less)
            || compare_reals(&self.data.upper, upper, &strict) != Some(std::cmp::Ordering::Less)
        {
            return Ok(crate::policy::decided_after_work(None));
        }
        let polynomial = root.polynomial();
        let (Some(lower_sign), Some(upper_sign)) = (
            crate::classify::real_sign(&polynomial.evaluate(lower), &strict),
            crate::classify::real_sign(&polynomial.evaluate(upper), &strict),
        ) else {
            return Ok(crate::policy::decided_after_work(None));
        };
        if lower_sign == RealSign::Zero || upper_sign == RealSign::Zero || lower_sign == upper_sign
        {
            return Ok(crate::policy::decided_after_work(None));
        }
        // This only competes with global promotion: a bounded pass keeps an
        // expensive complete tower sign from replacing a cheaper promotion.
        let sign = policy.bounded_exact_predicate_pass(|| {
            self.polynomial_sign(polynomial.coefficients(), policy)
        })?;
        let Some(sign) = decided!(crate::policy::optional_predicate(sign), Ok) else {
            return Ok(crate::policy::decided_after_work(None));
        };
        Ok(Classification::Decided(Some(if sign == RealSign::Zero {
            std::cmp::Ordering::Equal
        } else if sign == lower_sign {
            std::cmp::Ordering::Less
        } else {
            std::cmp::Ordering::Greater
        })))
    }

    /// Compare with an exact scalar or native selected root. Retained equality,
    /// a common field or isolator refinement can settle the order before
    /// projection. The decision inherits this parameter's construction policy.
    /// A refused scope blocks equality reuse and publication. An exhausted
    /// proof cannot authorize a terminal approximation.
    pub(crate) fn cmp_bezier_parameter(
        &self,
        other: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        use crate::policy::{classification_after_work, decided_after_work, optional_predicate};
        self.validate_policy(policy)?;
        decided!(decided_after_work(()), Ok);
        decided!(policy.consume_retained_policy(self.data.policy), Ok);
        if let Some(value) = other.scalar() {
            return self.order_to_real(value, policy);
        }
        if let BezierParameter2::Algebraic(native) = other
            && self.data.projection.proved_equal_to(native)
        {
            // A boundary arrangement asks the same equality at every
            // consumer of one contact. Its exact proof can dominate a whole
            // stroke reconstruction, so reuse it for this root identity.
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-parameter-comparison",
                "retained-native-equality",
            );
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        if let Some(scalar) = self.projective_scalar() {
            let field = scalar.denominator.field();
            if let Some(root) = decided!(
                recursive_field_retained_parameter_value(&field, &other.clone().into(), policy)?,
                Ok
            ) && let Some(difference) = decided!(
                optional_recursive_image(
                    scalar
                        .denominator
                        .multiply(&root)
                        .and_then(|product| scalar.numerator.subtract(&product))
                ),
                Ok
            ) && let Some(sign) = decided!(
                optional_predicate(policy.strict_predicate_pass(|| difference.sign(policy))?),
                Ok
            ) {
                // The positive projective denominator preserves order. This
                // native root is already a generator of the formula's field;
                // compare there before refining equal enclosures or projecting
                // a new scalar that would discard their shared identity.
                return Ok(Classification::Decided(match sign {
                    RealSign::Negative => std::cmp::Ordering::Less,
                    RealSign::Zero => std::cmp::Ordering::Equal,
                    RealSign::Positive => std::cmp::Ordering::Greater,
                }));
            }
        }
        if let Some((_, order)) = decided!(
            self.coefficient_root_order(&bezier_parameter_root_representation(other)?, policy)?,
            Ok
        ) {
            return Ok(Classification::Decided(order));
        }
        let BezierParameter2::Algebraic(selection) = other else {
            unreachable!("represented native parameters returned above")
        };
        let strict = policy.strict_counterpart();
        let mut native_refinement = BezierParameterRefinement2::new(other, &strict);
        let mut selected = self.clone();
        let mut is_other_root = false;
        let mut refinement_steps = 0_usize;
        loop {
            selected = decided!(
                classification_after_work(selected.refined(refinement_steps, policy)?),
                Ok
            );
            let refined_native = decided!(native_refinement.refine_to(refinement_steps)?, Ok);
            let BezierParameter2::Algebraic(other) = refined_native else {
                return selected.order_to_real(
                    refined_native
                        .scalar()
                        .expect("a refined root may become represented"),
                    policy,
                );
            };
            if compare_reals(
                &selected.data.upper,
                other.interval().start(),
                &CurveContext::STRICT,
            ) == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Less));
            }
            if compare_reals(
                other.interval().end(),
                &selected.data.lower,
                &CurveContext::STRICT,
            ) == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Greater));
            }
            if refinement_steps == 0 {
                // Reconstructed formula roots need not own a polynomial-root
                // authority, even when they equal this native endpoint.
                // Replay its defining relation in the retained field before
                // trying to separate equal values through deeper refinement.
                // A common divisor of the two defining relations decides
                // equality without the Sturm-Tarski sign chain of their
                // product, whose field coefficients grow at each remainder.
                is_other_root = match decided!(
                    policy.bounded_exact_predicate_pass(|| {
                        selected.polynomial_vanishes(selection.polynomial().coefficients(), policy)
                    })?,
                    Ok
                ) {
                    Some(vanishes) => vanishes,
                    None => {
                        decided!(
                            crate::policy::optional_predicate(
                                policy.bounded_exact_predicate_pass(|| {
                                    selected.polynomial_sign(
                                        selection.polynomial().coefficients(),
                                        policy,
                                    )
                                })?
                            ),
                            Ok
                        ) == Some(RealSign::Zero)
                    }
                };
            }
            if is_other_root
                && compare_reals(
                    selection.interval().start(),
                    &selected.data.lower,
                    &CurveContext::STRICT,
                ) == Some(std::cmp::Ordering::Less)
                && compare_reals(
                    &selected.data.upper,
                    selection.interval().end(),
                    &CurveContext::STRICT,
                ) == Some(std::cmp::Ordering::Less)
            {
                // A strict interior bracket and the native singleton proof
                // select this root, rather than another zero of the relation.
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-parameter-comparison",
                    "native-root-replay",
                );
                self.data.projection.retain_equal(selection);
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            if policy.has_bounded_exact_predicate_budget() && refinement_steps >= 8 {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            if refinement_steps == 15
                && !is_other_root
                && let Some(order) =
                    decided!(selected.order_by_simple_root_sign(selection, policy)?, Ok)
            {
                return Ok(Classification::Decided(order));
            }
            if refinement_steps == 15 || refinement_steps >= 512 {
                // Equal formulas can require radical-sheet replay even when
                // their native endpoint is already a coefficient-field root.
                // Give that exact authority a turn after the cheap interval
                // pass, before spending hundreds of bisections on equality.
                // If it declines, the progressively retained brackets still
                // supply the full former refinement route.
                let exact = policy.strict_predicate_pass(|| {
                    match selected.promoted_bezier_parameter_complete(policy)? {
                        Classification::Decided(parameter) => {
                            parameter.cmp_by_refinement_with_policy(refined_native, policy)
                        }
                        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                    }
                })?;
                let exact = classification_after_work(exact);
                if exact.is_resource_failure() {
                    return Ok(exact);
                }
                if let Classification::Decided(order) = exact {
                    if order == std::cmp::Ordering::Equal {
                        self.data.projection.retain_equal(selection);
                    }
                    return Ok(exact);
                }
                if refinement_steps >= 512 {
                    if policy.permits_approximate_512() {
                        policy.observe_approximate_512();
                        return Ok(Classification::Decided(std::cmp::Ordering::Equal));
                    }
                    return Ok(exact);
                }
            }
            refinement_steps = refinement_steps
                .checked_mul(2)
                .and_then(|steps| steps.checked_add(1))
                .ok_or_else(|| {
                    CurveError::Topology("recursive projective/Bezier refinement overflow".into())
                })?;
        }
    }

    /// Recover a native Bézier parameter after checking policy compatibility. Reuse the
    /// shared projection or attempt strict chart replay, followed when applicable by the
    /// retained polynomial, monotone or scalar authority. Cache a completed projection for
    /// later users of this same selection.
    /// A refused scope blocks cache reuse and publication. Storage and budget refusals
    /// during chart replay propagate to the caller.
    pub(crate) fn promoted_bezier_parameter_complete(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        use crate::policy::{classification_after_work, decided_after_work, optional_predicate};
        self.validate_policy(policy)?;
        decided!(decided_after_work(()), Ok);
        if let Some(parameter) = self.data.projection.parameter.get() {
            return Ok(Classification::Decided(parameter.clone()));
        }
        let projected = policy.strict_predicate_pass(|| {
            if let Some(chart) = &self.data.projection.chart {
                let replayed = match chart.source.promoted_bezier_parameter_complete(policy)? {
                    Classification::Decided(source) => source.projective_image_unbounded(
                        &chart.numerator,
                        &chart.denominator,
                        policy,
                    )?,
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                };
                if let Some(parameter) = decided!(optional_predicate(replayed), Ok) {
                    return Ok(Classification::Decided(parameter));
                }
                // Reusing a source chart is an additional replay route. Its
                // native conversion may be unresolved even when the mapped
                // polynomial has a simpler exact projection.
            }
            if let Some(authority) = self.polynomial_authority() {
                return authority.promoted_parameter(self, policy);
            }
            if let Some(authority) = self.monotone_authority() {
                return authority.promoted_mapped_parameter(policy);
            }
            let scalar = self
                .projective_scalar()
                .expect("a non-monotone recursive parameter owns a projective scalar");
            if let Some(value) = scalar.exact_real_value() {
                return Ok(Classification::Decided(BezierParameter2::Exact(value)));
            }
            match scalar.represented_value(policy)? {
                Classification::Decided(represented) => {
                    BezierParameter2::from_algebraic_root_representation_unbounded(
                        &represented,
                        policy,
                    )
                }
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            }
        })?;
        let projected = classification_after_work(projected);
        if let Classification::Decided(parameter) = projected {
            let _ = self.data.projection.parameter.set(parameter);
            return Ok(Classification::Decided(
                self.data
                    .projection
                    .parameter
                    .get()
                    .expect("strict projection was retained")
                    .clone(),
            ));
        }
        Ok(projected)
    }

    /// Transport the selected parameter to `1 - t` with its retained policy.
    /// On a monotone contact the reversed chart shares the original source bracket.
    /// The unit slope magnitude proves invertibility, but composing
    /// a retained authority can still fail or exhaust the work scope.
    pub(crate) fn unit_complement(&self) -> CurveResult<Self> {
        crate::policy::check_curve_work()?;
        crate::policy::require_projection(self.affine_image_unbounded(
            &Real::from(-1_i8),
            &Real::one(),
            &self.data.policy,
        )?)
    }

    /// Apply t ↦ scale·t + offset on the real parameter line. Require a strictly decidable
    /// nonzero scale. Transport a monotone or polynomial authority through its chart, or
    /// update the projective numerator over its existing denominator. Scalar affine-form
    /// identities compose with the same map.
    pub(crate) fn affine_image_unbounded(
        &self,
        scale: &Real,
        offset: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        match real_sign(scale, &CurveContext::STRICT) {
            Some(RealSign::Positive | RealSign::Negative) => {}
            Some(RealSign::Zero) => return Err(CurveError::InvalidBezierRange),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        if let Some(authority) = self.monotone_authority() {
            let authority = decided!(
                authority.composed_map(
                    &[offset.clone(), scale.clone()],
                    &[Real::one(), Real::zero()],
                    policy,
                )?,
                Ok
            );
            return Self::from_mapped_monotone(authority, policy);
        }
        if self.polynomial_authority().is_some() {
            return self.projective_image_unbounded(
                &[offset.clone(), scale.clone()],
                &[Real::one(), Real::zero()],
                policy,
            );
        }
        let scalar = self
            .projective_scalar()
            .expect("a non-monotone recursive parameter owns a projective scalar");
        let numerator = decided!(
            Classification::from(scalar.numerator.scale(scale).and_then(|numerator| {
                scalar
                    .denominator
                    .scale(offset)
                    .and_then(|constant| numerator.add(&constant))
            })),
            Ok
        );
        Self::new(
            RecursiveQuadraticProjectiveScalar {
                numerator,
                denominator: scalar.denominator.clone(),
            },
            policy,
        )
        .map(|result| {
            result.map(|parameter| match self.affine_form_source() {
                Some(form) => {
                    let [a, b, c] = form.coefficients();
                    parameter.with_affine_form_identity(form.source().affine_form(
                        scale * a,
                        scale * b,
                        scale * c + offset,
                    ))
                }
                None => parameter,
            })
        })
    }

    /// Apply (n₀ + n₁t)/(d₀ + d₁t) without clipping to the unit range. Reject a singular
    /// chart. For a polynomial root, establish a finite bracket and compose with the
    /// original chart before transforming the equation. The scalar path normalizes the
    /// denominator to a positive value and reports a pole as boundary uncertainty.
    pub(crate) fn projective_image_unbounded(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        let derivative = &numerator[1] * &denominator[0] - &numerator[0] * &denominator[1];
        match real_sign(&derivative, &CurveContext::STRICT) {
            Some(RealSign::Positive | RealSign::Negative) => {}
            Some(RealSign::Zero) => return Err(CurveError::InvalidBezierRange),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        if let Some(authority) = self.monotone_authority() {
            let authority = decided!(authority.composed_map(numerator, denominator, policy)?, Ok);
            return Self::from_mapped_monotone(authority, policy);
        }
        if self.polynomial_authority().is_some() {
            let denominator_sign =
                policy.strict_predicate_pass(|| self.polynomial_sign(denominator, policy))?;
            match denominator_sign {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let mut refinement_steps = self.data.refinement_steps;
            let (refined, first, second) = loop {
                let refined = decided!(
                    policy.strict_predicate_pass(|| self.refined(refinement_steps, policy))?,
                    Ok
                );
                let map = |source: &Real| -> CurveResult<Option<(RealSign, Real)>> {
                    let mapped_denominator = &denominator[0] + &denominator[1] * source;
                    let Some(sign @ (RealSign::Positive | RealSign::Negative)) =
                        real_sign(&mapped_denominator, &CurveContext::STRICT)
                    else {
                        return Ok(None);
                    };
                    Ok(Some((
                        sign,
                        ((&numerator[0] + &numerator[1] * source) / mapped_denominator)?,
                    )))
                };
                if let (Some((first_sign, first)), Some((second_sign, second))) =
                    (map(&refined.data.lower)?, map(&refined.data.upper)?)
                    && first_sign == second_sign
                {
                    break (refined, first, second);
                }
                refinement_steps = refinement_steps
                    .checked_mul(2)
                    .and_then(|steps| steps.checked_add(1))
                    .ok_or_else(|| {
                        CurveError::Topology(
                            "recursive local projective refinement overflow".into(),
                        )
                    })?;
            };
            let (lower, upper) =
                if real_sign(&derivative, &CurveContext::STRICT) == Some(RealSign::Positive) {
                    (first, second)
                } else {
                    (second, first)
                };
            let (source, numerator, denominator) = match &self.data.projection.chart {
                Some(chart) => {
                    let compose = |row: &[Real; 2]| {
                        std::array::from_fn(|i| {
                            &row[0] * &chart.denominator[i] + &row[1] * &chart.numerator[i]
                        })
                    };
                    (
                        chart.source.clone(),
                        compose(numerator),
                        compose(denominator),
                    )
                }
                None => (self.clone(), numerator.clone(), denominator.clone()),
            };
            let (numerator, denominator) =
                crate::bezier_parameter::normalized_projective_chart(numerator, denominator);
            if numerator[0].zero_status() == ZeroKnowledge::Zero
                && denominator[1].zero_status() == ZeroKnowledge::Zero
                && numerator[1] == denominator[0]
            {
                // The composed bijection is the identity. Keep the original
                // selected root and its shared certificates, without growing
                // either a construction chain or polynomial common scale.
                if lower == source.data.lower && upper == source.data.upper {
                    return Ok(Classification::Decided(source));
                }
                // Refinement performed between inverse maps still belongs
                // to this root. Keep its tighter certified bracket, while
                // reusing the original relation and projection authority.
                return Ok(Classification::Decided(Self {
                    data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                        projection: source.data.projection.clone(),
                        authority: BezierRecursiveProjectiveParameterAuthority2::Polynomial {
                            authority: source
                                .polynomial_authority()
                                .expect("an identity chart retains its polynomial source")
                                .clone(),
                            endpoint_signs: if lower == upper {
                                [RealSign::Zero; 2].map(OnceLock::from)
                            } else {
                                std::array::from_fn(|_| OnceLock::new())
                            },
                        },
                        lower,
                        upper,
                        refinement_steps: refined
                            .data
                            .refinement_steps
                            .max(source.data.refinement_steps),
                        identity: source.data.identity.clone(),
                        line_branch: source.data.line_branch,
                        policy: source.data.policy,
                    }),
                }));
            }
            let source_authority = source
                .polynomial_authority()
                .expect("a polynomial chart retains its original polynomial root");
            let coefficients = decided!(
                source_authority.projective_image_coefficients(&numerator, &denominator),
                Ok
            );
            let field = source_authority.field.clone();
            let projection = Arc::new(BezierRecursiveParameterProjection2 {
                parameter: OnceLock::new(),
                equal_natives: Mutex::default(),
                chart: Some(Arc::new(BezierRecursiveParameterChart2 {
                    source,
                    numerator,
                    denominator,
                })),
            });
            // The transformed polynomial can have a different orientation.
            // Only an exact point bracket preserves its zero endpoint signs.
            let endpoint_signs = if lower == upper {
                [RealSign::Zero; 2].map(OnceLock::from)
            } else {
                std::array::from_fn(|_| OnceLock::new())
            };
            return Ok(Classification::Decided(Self {
                data: Arc::new(BezierRecursiveProjectiveParameterData2 {
                    projection,
                    authority: BezierRecursiveProjectiveParameterAuthority2::Polynomial {
                        authority: Arc::new(decided!(
                            BezierRecursivePolynomialParameterAuthority2::new(field, coefficients,),
                            Ok
                        )),
                        endpoint_signs,
                    },
                    lower,
                    upper,
                    refinement_steps: refined.data.refinement_steps,
                    identity: None,
                    line_branch: 0,
                    policy: policy.retained_object_policy(),
                }),
            }));
        }
        let scalar = self
            .projective_scalar()
            .expect("a non-monotone recursive parameter owns a projective scalar");
        let combine = |coefficients: &[Real; 2]| {
            scalar
                .denominator
                .scale(&coefficients[0])?
                .add(&scalar.numerator.scale(&coefficients[1])?)
        };
        let mapped_numerator = decided!(Classification::from(combine(numerator)), Ok);
        let mut mapped_denominator = decided!(Classification::from(combine(denominator)), Ok);
        let mut mapped_numerator = mapped_numerator;
        match mapped_denominator.sign(&policy.strict_counterpart())? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Negative) => {
                mapped_numerator = mapped_numerator
                    .scale(&Real::from(-1_i8))
                    .expect("recursive projective negation preserves its field");
                mapped_denominator = mapped_denominator
                    .scale(&Real::from(-1_i8))
                    .expect("recursive projective negation preserves its field");
            }
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        Self::new(
            RecursiveQuadraticProjectiveScalar {
                numerator: mapped_numerator,
                denominator: mapped_denominator,
            },
            policy,
        )
    }

    /// Refine to the requested cumulative step count and return the lower bound, arithmetic
    /// midpoint and upper bound. The midpoint represents the enclosure for consumers that
    /// need a finite sample. Only a point bracket certifies it as the selected root by the
    /// bounds alone.
    pub(crate) fn finite_projection_interval(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Real, Real, Real)>> {
        let refined = decided!(self.refined(refinement_steps, policy)?, Ok);
        let lower = refined.data.lower.clone();
        let upper = refined.data.upper.clone();
        let representative = ((&lower + &upper) / Real::from(2_u8))?;
        Ok(Classification::Decided((lower, representative, upper)))
    }
}

impl BezierRecursiveQuadraticLineParameterMapSystem2 {
    /// Look up the first retained line contact with the supplied signed branch tag. A tag
    /// absent from this system is a topology error.
    pub(super) fn contact(
        &self,
        branch: i8,
    ) -> CurveResult<&BezierRecursiveQuadraticLineContactSystem2> {
        self.contacts
            .iter()
            .find(|contact| contact.branch == branch)
            .ok_or_else(|| {
                CurveError::Topology(
                    "a recursive quadratic line contact lost its retained branch".into(),
                )
            })
    }

    /// Compare the selected cusp-semicircle contact to a real chart parameter. Reuse a known
    /// endpoint order or require a parameter in the closed unit interval. For an interior
    /// comparison, sign the retained diameter and radius expression in the contact field.
    /// Its positive sign places the contact first.
    pub(super) fn contact_order_to_real(
        &self,
        contact: &BezierAlgebraicCuspSemicircleChordContact2,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        if let Some(order) = algebraic_cusp_semicircle_endpoint_contact_order(
            contact.cusp_location,
            parameter,
            policy,
        ) {
            return Ok(order);
        }
        match in_closed_unit_interval(parameter, policy) {
            Some(true) => {}
            Some(false) => return Err(CurveError::InvalidBezierParameter),
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
        let retained = self.contact(contact.branch)?;
        let one_minus = Real::one() - parameter;
        let parameter_denominator = &one_minus * &one_minus + parameter * parameter;
        let radial_coefficient = Real::one() - Real::from(2_i8) * parameter;
        let predicate = decided!(
            Classification::from(retained.diameter.scale(&parameter_denominator).and_then(
                |diameter| {
                    retained
                        .radius_squared_denominator
                        .scale(&radial_coefficient)
                        .and_then(|radius| diameter.subtract(&radius))
                }
            )),
            Ok
        );
        Ok(predicate.sign(policy)?.map(|sign| match sign {
            RealSign::Positive => std::cmp::Ordering::Less,
            RealSign::Zero => std::cmp::Ordering::Equal,
            RealSign::Negative => std::cmp::Ordering::Greater,
        }))
    }

    /// Signs an exact point against the support-center/contact radial in the
    /// contact map's existing quadratic tower. The contact and center were
    /// normalized together when the map was authored, so this must not route
    /// through the general three-carrier field merge.
    pub(super) fn radial_oriented_side_to_exact_point(
        &self,
        contact: &BezierAlgebraicCuspSemicircleChordContact2,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::classify::LineSide>> {
        let retained = self.contact(contact.branch)?;
        let field = retained.point.denominator.field();
        let center = decided!(Classification::from(self.center.lifted_to(&field)), Ok);
        let exact_x = RealInterval {
            lower: point.x().clone(),
            upper: point.x().clone(),
        };
        let exact_y = RealInterval {
            lower: point.y().clone(),
            upper: point.y().clone(),
        };
        let zero = Real::zero();
        let mut terminal_refined = false;
        for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            let (Classification::Decided(contact_bounds), Classification::Decided(center_bounds)) = (
                retained.point.bounds_refined(refinement_steps),
                center.bounds_refined(refinement_steps),
            ) else {
                continue;
            };
            terminal_refined |= refinement_steps == 512;
            let center_x = real_interval_from_axis(&center_bounds, Axis2::X);
            let center_y = real_interval_from_axis(&center_bounds, Axis2::Y);
            let radial_x = real_interval_from_axis(&contact_bounds, Axis2::X).subtract(&center_x);
            let radial_y = real_interval_from_axis(&contact_bounds, Axis2::Y).subtract(&center_y);
            let target_x = exact_x.subtract(&center_x);
            let target_y = exact_y.subtract(&center_y);
            let Some(cross) = radial_x.multiply(&target_y).and_then(|first| {
                radial_y
                    .multiply(&target_x)
                    .map(|second| first.subtract(&second))
            }) else {
                continue;
            };
            if compare_reals(&cross.lower, &zero, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Greater)
            {
                return Ok(Classification::Decided(crate::classify::LineSide::Left));
            }
            if compare_reals(&cross.upper, &zero, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(crate::classify::LineSide::Right));
            }
            if compare_reals(&cross.lower, &zero, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Equal)
                && compare_reals(&cross.upper, &zero, &CurveContext::STRICT)
                    == Some(std::cmp::Ordering::Equal)
            {
                return Ok(Classification::Decided(crate::classify::LineSide::On));
            }
        }
        if terminal_refined && policy.permits_approximate_512() {
            policy.observe_approximate_512();
            return Ok(Classification::Decided(crate::classify::LineSide::On));
        }
        let point = decided!(
            Classification::from((|| {
                Ok(BezierRecursiveQuadraticProjectivePoint2 {
                    x: field.constant(point.x().clone())?,
                    y: field.constant(point.y().clone())?,
                    denominator: field.constant(Real::one())?,
                })
            })()),
            Ok
        );
        BezierRecursiveQuadraticProjectivePoint2::oriented_side(
            &center,
            &retained.point,
            &point,
            false,
            policy,
        )
    }

    /// Sign the weighted sum of the retained tangent cross term and the angular tangent term
    /// scaled by the supplied turn. Look up the selected contact by branch and evaluate in
    /// its field under the caller's policy. Missing branch or failed field arithmetic gives
    /// a topology error.
    pub(super) fn tangent_cross_dot_linear_combination_sign(
        &self,
        contact: &BezierAlgebraicCuspSemicircleChordContact2,
        cross_scale: &Real,
        dot_scale: &Real,
        turn: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let retained = self.contact(contact.branch)?;
        let expression = decided!(
            Classification::from(retained.tangent_cross.scale(cross_scale).and_then(|cross| {
                retained
                    .angular_tangent
                    .scale(&(dot_scale * turn))
                    .and_then(|dot| cross.add(&dot))
            })),
            Ok
        );
        let sign = expression.sign(policy)?;
        Ok(sign)
    }

    /// Request a certified box for the selected branch's homogeneous point at the given
    /// source refinement count. A missing branch yields unsupported uncertainty, and
    /// unresolved coordinate bounds propagate.
    pub(super) fn contact_bounds_refined(
        &self,
        contact: &BezierAlgebraicCuspSemicircleChordContact2,
        refinement_steps: usize,
    ) -> Classification<Aabb2> {
        let Ok(contact) = self.contact(contact.branch) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        contact.point.bounds_refined(refinement_steps)
    }
}

impl BezierRecursiveQuadraticParallelEvaluation2 {
    /// Evaluate at the selected target before lifting into its speed field.
    /// Preserve map failures and the cost of lifting through the speed extension,
    /// including refused zero coefficients or a stopped work scope.
    pub(super) fn polynomial_value(
        &self,
        coefficients: &[RecursiveQuadraticValue],
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        self.speed_field
            .lift(&self.embedding.polynomial_value(coefficients)?)
    }

    /// Combine the evaluated rational and radical coefficients as R + Q·speed.
    /// Preserve transport, multiplication and addition failures in evaluation order.
    pub(super) fn expression_value(
        &self,
        expression: &BezierRecursiveQuadraticParallelExpression2,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        let rational = self.polynomial_value(&expression.rational)?;
        let radical = self.polynomial_value(&expression.radical)?;
        radical
            .multiply(&self.speed)
            .and_then(|term| rational.add(&term))
    }

    /// Place the certificate’s source isolators and selected candidate on their
    /// mapped axes, retaining other target-base selections. Rank or index
    /// mismatch returns absence. A refused tuple or equation copy stops
    /// the replay. The caller remains responsible for the selection proof.
    pub(super) fn source_box(
        &self,
        certificate: &BezierDenseSelectedCandidateBox2,
    ) -> Classification<Option<Vec<AlgebraicRootRepresentation>>> {
        if certificate.sources.len() != self.embedding.rebase.axes().len() {
            return Classification::Decided(None);
        }
        let base = self.embedding.rebase.target_base().sources();
        let mut sources = decided!(crate::storage::workspace(base.len()));
        for source in base {
            sources.push(decided!(hypersolve::refine_source_bounds(source, 0)));
        }
        for (source, axis) in certificate.sources.iter().zip(self.embedding.rebase.axes()) {
            let Some(slot) = sources.get_mut(*axis) else {
                return Classification::Decided(None);
            };
            *slot = decided!(hypersolve::refine_source_bounds(source, 0));
        }
        let Some(slot) = sources.get_mut(self.embedding.target_axis) else {
            return Classification::Decided(None);
        };
        *slot = decided!(hypersolve::refine_source_bounds(&certificate.candidate, 0));
        Classification::Decided(Some(sources))
    }
}

impl BezierRecursiveQuadraticParallelExpression2 {
    /// Store the rational and radical coefficient polynomials for R + Q√S with the shared
    /// squared-speed polynomial S. Initialize an empty norm cache. The caller supplies
    /// compatible field coefficients and selects the positive-speed sheet during evaluation.
    pub(super) fn new(
        rational: Vec<RecursiveQuadraticValue>,
        radical: Vec<RecursiveQuadraticValue>,
        speed_squared: Arc<[RecursiveQuadraticValue]>,
    ) -> Self {
        Self {
            rational,
            radical,
            speed_squared,
            squared_magnitude: Arc::new(OnceLock::new()),
        }
    }

    /// Compute and share the coefficients of R² − Q²S. A zero of this polynomial still
    /// requires a sheet test for R + Q√S. Check the work scope even for a cache hit.
    /// Failed arithmetic keeps its reason and leaves a cold cache available for retry.
    pub(super) fn squared_magnitude_difference(
        &self,
    ) -> Result<&[RecursiveQuadraticValue], UncertaintyReason> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        if self.squared_magnitude.get().is_none() {
            let rational_squared =
                recursive_quadratic_polynomial_multiply(&self.rational, &self.rational)?;
            let radical_squared =
                recursive_quadratic_polynomial_multiply(&self.radical, &self.radical)?;
            let radical_speed =
                recursive_quadratic_polynomial_multiply(&radical_squared, &self.speed_squared)?;
            let magnitude =
                recursive_quadratic_polynomial_combine(&rational_squared, &radical_speed, true)?;
            let _ = self.squared_magnitude.set(magnitude);
        }
        self.squared_magnitude
            .get()
            .map(Vec::as_slice)
            .ok_or(UncertaintyReason::Unsupported)
    }

    /// Signs A+B*sqrt(S) through the retained parameter's polynomial
    /// authority. Strict positive speed and component signs select the
    /// authored sheet; a squared magnitude alone cannot certify cancellation.
    pub(super) fn sign_with_positive_speed(
        &self,
        policy: &CurveContext,
        mut polynomial_sign: impl FnMut(
            &[RecursiveQuadraticValue],
        ) -> CurveResult<Classification<RealSign>>,
    ) -> CurveResult<Classification<RealSign>> {
        match policy.strict_predicate_pass(|| polynomial_sign(&self.speed_squared))? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "a recursive parallel target had negative speed squared".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let rational_sign = polynomial_sign(&self.rational)?;
        if rational_sign.is_resource_failure() {
            return Ok(rational_sign);
        }
        let radical_sign = polynomial_sign(&self.radical)?;
        if radical_sign.is_resource_failure() {
            return Ok(radical_sign);
        }
        if let (Classification::Decided(rational), Classification::Decided(radical)) =
            (&rational_sign, &radical_sign)
            && let Some(sign) = same_positive_root_sheet_signs(*rational, *radical)
        {
            return Ok(Classification::Decided(sign));
        }
        let magnitude = decided!(
            Classification::from(self.squared_magnitude_difference()),
            Ok
        );
        let magnitude_sign = polynomial_sign(magnitude)?;
        Ok(positive_root_sum_sign_from_components(
            rational_sign,
            radical_sign,
            magnitude_sign,
        ))
    }
}

impl BezierRecursiveQuadraticProjectivePoint2 {
    /// Enclose homogeneous x, y and weight in order for a determinant.
    /// Stop on the first unavailable component. A missing enclosure
    /// permits refinement. A resource refusal stops the predicate.
    pub(in crate::bezier_offset) fn homogeneous_intervals(
        &self,
        steps: usize,
    ) -> Result<[RealInterval; 3], UncertaintyReason> {
        Ok([
            self.x.interval(steps, None)?,
            self.y.interval(steps, None)?,
            self.denominator.interval(steps, None)?,
        ])
    }

    /// Reuses the selected generators' scalar witnesses without projecting
    /// independent coordinate roots. The point already owns the nonzero
    /// denominator certificate; its original field remains authoritative.
    pub(super) fn exact_point_with_retained_witnesses(&self) -> Option<Point2> {
        let inverse = self
            .denominator
            .exact_real_value_with_retained_witnesses()?
            .inverse_ref_assuming_nonzero()
            .ok()?;
        Some(Point2::new(
            self.x.exact_real_value_with_retained_witnesses()? * &inverse,
            self.y.exact_real_value_with_retained_witnesses()? * inverse,
        ))
    }

    /// Publishes standalone exact coordinate roots only for consumers that
    /// cannot operate on this correlated projective point directly.
    pub(super) fn represented_coordinates(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
        let coordinate = |numerator: &RecursiveQuadraticValue| {
            RecursiveQuadraticProjectiveScalar {
                numerator: numerator.clone(),
                denominator: self.denominator.clone(),
            }
            .represented_value(policy)
        };
        let x = decided!(coordinate(&self.x)?, Ok);
        let y = decided!(coordinate(&self.y)?, Ok);
        Ok(Classification::Decided([x, y]))
    }

    /// Match the denominator's tower to an equivalent target tower, rebase all three
    /// homogeneous components through the same generator correspondence, and lift them into
    /// the target. Missing correspondences give `Unsupported`. Propagate lift failures.
    pub(super) fn embedded_to_equivalent_field(
        &self,
        field: &RecursiveQuadraticField,
    ) -> Result<Self, UncertaintyReason> {
        let source_field = self.denominator.field();
        let (target_base, embeddings) =
            source_field.extension_embeddings_to_equivalent_tower(field)?;
        Self {
            x: self
                .x
                .rebased_to_equivalent_base(target_base.clone(), &embeddings)?,
            y: self
                .y
                .rebased_to_equivalent_base(target_base.clone(), &embeddings)?,
            denominator: self
                .denominator
                .rebased_to_equivalent_base(target_base, &embeddings)?,
        }
        .lifted_to(field)
    }

    /// Rebuild the denominator's tower over an equivalent selected base. Use the resulting
    /// generator correspondence for both numerators and the denominator, then lift into the
    /// rebuilt field. Propagate the first failed component transport.
    pub(super) fn rebased_to_equivalent_base(
        &self,
        target_base: Arc<RecursiveQuadraticBaseField>,
    ) -> Result<Self, UncertaintyReason> {
        let source_field = self.denominator.field();
        let (target_field, embeddings) =
            source_field.rebased_to_equivalent_base(target_base.clone())?;
        Self {
            x: self
                .x
                .rebased_to_equivalent_base(target_base.clone(), &embeddings)?,
            y: self
                .y
                .rebased_to_equivalent_base(target_base.clone(), &embeddings)?,
            denominator: self
                .denominator
                .rebased_to_equivalent_base(target_base, &embeddings)?,
        }
        .lifted_to(&target_field)
    }

    /// Lift both numerators and their shared denominator into a field containing the source
    /// as an ancestor. Preserve the reason if any lift fails.
    pub(super) fn lifted_to(
        &self,
        field: &RecursiveQuadraticField,
    ) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            x: field.lift(&self.x)?,
            y: field.lift(&self.y)?,
            denominator: field.lift(&self.denominator)?,
        })
    }

    /// Move the homogeneous point into the target field through the supplied generator
    /// embeddings. All three components must embed successfully for the point to be
    /// returned.
    pub(super) fn embedded_to(
        &self,
        field: &RecursiveQuadraticField,
        embeddings: &[RecursiveQuadraticExtensionEmbedding],
    ) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            x: field.embed_value(&self.x, embeddings)?,
            y: field.embed_value(&self.y, embeddings)?,
            denominator: field.embed_value(&self.denominator, embeddings)?,
        })
    }

    /// Embeds two projective points in their least retained common quadratic
    /// tower. Ancestor fields only gain zero radical coefficients; divergent
    /// descendants append their already-certified positive generators.
    pub(super) fn joined_pair(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(RecursiveQuadraticField, Self, Self)>>> {
        let first_field = self.denominator.field();
        if let Some(other) = decided!(optional_recursive_image(other.lifted_to(&first_field)), Ok) {
            return Ok(Classification::Decided(Some((
                first_field,
                self.clone(),
                other,
            ))));
        }
        let second_field = other.denominator.field();
        if let Some(first) = decided!(optional_recursive_image(self.lifted_to(&second_field)), Ok) {
            return Ok(Classification::Decided(Some((
                second_field,
                first,
                other.clone(),
            ))));
        }
        let (joined, embeddings) = match first_field.joined_with(&second_field, policy)? {
            Classification::Decided(Some(joined)) => joined,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let (Some(first), Some(second)) = (
            decided!(optional_recursive_image(self.lifted_to(&joined)), Ok),
            decided!(
                optional_recursive_image(other.embedded_to(&joined, &embeddings)),
                Ok
            ),
        ) else {
            return Ok(Classification::Decided(None));
        };
        Ok(Classification::Decided(Some((
            joined.clone(),
            first,
            second,
        ))))
    }

    /// Signs `(end-start) x (point-start)` without materializing affine
    /// coordinates. Projective denominators in this authority are positive,
    /// so their product cannot reverse the oriented-area sign.
    pub(super) fn oriented_side(
        start: &Self,
        end: &Self,
        point: &Self,
        certified_nonzero: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::classify::LineSide>> {
        let (field, mut start, mut end) = match start.joined_pair(end, policy)? {
            Classification::Decided(Some(joined)) => joined,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let point =
            if let Some(point) = decided!(optional_recursive_image(point.lifted_to(&field)), Ok) {
                point
            } else {
                let point_field = point.denominator.field();
                if let (Some(lifted_start), Some(lifted_end)) = (
                    decided!(optional_recursive_image(start.lifted_to(&point_field)), Ok),
                    decided!(optional_recursive_image(end.lifted_to(&point_field)), Ok),
                ) {
                    start = lifted_start;
                    end = lifted_end;
                    point.clone()
                } else {
                    let (joined, embeddings) = match field.joined_with(&point_field, policy)? {
                        Classification::Decided(Some(joined)) => joined,
                        Classification::Decided(None) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
                    let (Some(lifted_start), Some(lifted_end), Some(embedded_point)) = (
                        decided!(optional_recursive_image(start.lifted_to(&joined)), Ok),
                        decided!(optional_recursive_image(end.lifted_to(&joined)), Ok),
                        decided!(
                            optional_recursive_image(point.embedded_to(&joined, &embeddings)),
                            Ok
                        ),
                    ) else {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    };
                    start = lifted_start;
                    end = lifted_end;
                    embedded_point
                }
            };
        // When the selected axes already have compact scalar witnesses, retain
        // the homogeneous determinant's factored construction instead of
        // first expanding four projective differences into the recursive
        // tensor basis.  The fused scalar products preserve shared operands
        // and exact cancellations recognized by Hyperreal's structural layer.
        let exact = |point: &Self| {
            Some([
                point.x.exact_real_value_with_retained_witnesses()?,
                point.y.exact_real_value_with_retained_witnesses()?,
                point
                    .denominator
                    .exact_real_value_with_retained_witnesses()?,
            ])
        };
        if let (Some(start), Some(end), Some(point)) = (exact(&start), exact(&end), exact(&point)) {
            let direction_x = Real::diff_of_products(&end[0], &start[2], &start[0], &end[2]);
            let direction_y = Real::diff_of_products(&end[1], &start[2], &start[1], &end[2]);
            let point_x = Real::diff_of_products(&point[0], &start[2], &start[0], &point[2]);
            let point_y = Real::diff_of_products(&point[1], &start[2], &start[1], &point[2]);
            let cross = Real::diff_of_products(&direction_x, &point_y, &direction_y, &point_x);
            let minimum_precision = if policy.has_bounded_exact_predicate_budget() {
                -128
            } else {
                -512
            };
            let sign = cross
                .immediate_sign()
                .or_else(|| cross.certified_sign_until(minimum_precision).sign())
                .or_else(|| {
                    (!policy.has_bounded_exact_predicate_budget())
                        .then(|| real_sign(&cross, policy))
                        .flatten()
                });
            if let Some(sign) = sign
                && (!certified_nonzero || sign != RealSign::Zero)
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-side",
                    "factored-compact-real-determinant",
                );
                return Ok(Classification::Decided(
                    crate::classify::LineSide::from_real_sign(sign),
                ));
            }
        }
        let (direction_x, direction_y, _) =
            decided!(Classification::from(end.difference_numerators(&start)), Ok);
        let (point_x, point_y, _) = decided!(
            Classification::from(point.difference_numerators(&start)),
            Ok
        );
        let cross = decided!(
            Classification::from(direction_x.multiply(&point_y).and_then(|first| {
                direction_y
                    .multiply(&point_x)
                    .and_then(|second| first.subtract(&second))
            })),
            Ok
        );
        let sign = if certified_nonzero {
            // A separate exact topological certificate already excludes the
            // zero sheet. Interval refinement is therefore complete and
            // avoids forming a potentially enormous tensor norm merely to
            // rediscover non-equality.
            cross.sign_with_nonzero_certificate()?
        } else {
            cross.sign(policy)?
        };
        Ok(sign.map(crate::classify::LineSide::from_real_sign))
    }

    /// Transform the two homogeneous numerators with the given matrix, adding each
    /// translation component times the shared denominator. Retain the denominator. Field
    /// arithmetic failures propagate without publishing a partial point.
    pub(super) fn transformed_affine(
        &self,
        m00: &Real,
        m01: &Real,
        m10: &Real,
        m11: &Real,
        tx: &Real,
        ty: &Real,
    ) -> Result<Self, UncertaintyReason> {
        let x = self
            .x
            .scale(m00)?
            .add(&self.y.scale(m01)?)?
            .add(&self.denominator.scale(tx)?)?;
        let y = self
            .x
            .scale(m10)?
            .add(&self.y.scale(m11)?)?
            .add(&self.denominator.scale(ty)?)?;
        Ok(Self {
            x,
            y,
            denominator: self.denominator.clone(),
        })
    }

    /// Applies `C + a(P-C) + b J(P-C) + T` in the retained recursive field.
    /// The result remains projective and shares the field tower; no Cartesian
    /// primitive element or independent coordinate root is introduced.
    pub(super) fn rotated_radial_image(
        &self,
        center: &Self,
        radial_scale: &Real,
        perpendicular_scale: &Real,
        translation_x: &Real,
        translation_y: &Real,
    ) -> Result<Self, UncertaintyReason> {
        let field = self.denominator.field();
        let center = center.lifted_to(&field)?;
        let denominator = self.denominator.multiply(&center.denominator)?;
        let point_x = self.x.multiply(&center.denominator)?;
        let point_y = self.y.multiply(&center.denominator)?;
        let center_x = center.x.multiply(&self.denominator)?;
        let center_y = center.y.multiply(&self.denominator)?;
        let one_minus_radial = Real::one() - radial_scale;
        let x = point_x
            .scale(radial_scale)?
            .add(&point_y.scale(&(-perpendicular_scale.clone()))?)?
            .add(&center_x.scale(&one_minus_radial)?)?
            .add(&center_y.scale(perpendicular_scale)?)?
            .add(&denominator.scale(translation_x)?)?;
        let y = point_x
            .scale(perpendicular_scale)?
            .add(&point_y.scale(radial_scale)?)?
            .add(&center_x.scale(&(-perpendicular_scale.clone()))?)?
            .add(&center_y.scale(&one_minus_radial)?)?
            .add(&denominator.scale(translation_y)?)?;
        Ok(Self { x, y, denominator })
    }

    /// Compare one Cartesian coordinate of two positive-denominator points in a common
    /// field. Try strict separation of quotient intervals first. A bounded pass stops after
    /// eight refinements. A complete pass can sign the difference of numerators for a shared
    /// denominator or the cross product difference otherwise.
    pub(super) fn same_field_axis_order(
        &self,
        other: &Self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        let (first, second) = match axis {
            Axis2::X => (&self.x, &other.x),
            Axis2::Y => (&self.y, &other.y),
        };
        // Most topology-event comparisons are strict and well separated.
        // Prove those from certified projective intervals before expanding a
        // deep recursive quadratic cross-product merely to recover its sign.
        // Equality and overlapping enclosures retain the complete exact path
        // below.
        for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            if policy.has_bounded_exact_predicate_budget() && refinement_steps > 8 {
                break;
            }
            let coordinate_interval =
                |numerator: &RecursiveQuadraticValue, denominator: &RecursiveQuadraticValue| {
                    optional_enclosure(numerator.interval(refinement_steps, None).and_then(
                        |bounds| {
                            bounds
                                .divide(&denominator.interval(refinement_steps, None)?)
                                .ok_or(UncertaintyReason::Unsupported)
                        },
                    ))
                };
            let (Some(first), Some(second)) = (
                decided!(coordinate_interval(first, &self.denominator), Ok),
                decided!(coordinate_interval(second, &other.denominator), Ok),
            ) else {
                continue;
            };
            if compare_reals(&first.upper, &second.lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-axis-order",
                    "interval-separated",
                );
                return Ok(Classification::Decided(std::cmp::Ordering::Less));
            }
            if compare_reals(&second.upper, &first.lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-axis-order",
                    "interval-separated",
                );
                return Ok(Classification::Decided(std::cmp::Ordering::Greater));
            }
        }
        if policy.has_bounded_exact_predicate_budget() {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        let numerator = if self.denominator.shares_storage(&other.denominator) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-projective-axis-order",
                "shared-denominator",
            );
            first.subtract(second)
        } else {
            first.multiply(&other.denominator).and_then(|first| {
                second
                    .multiply(&self.denominator)
                    .and_then(|second| first.subtract(&second))
            })
        };
        let numerator = decided!(Classification::from(numerator), Ok);
        Ok(numerator.sign(policy)?.map(|sign| match sign {
            RealSign::Negative => std::cmp::Ordering::Less,
            RealSign::Zero => std::cmp::Ordering::Equal,
            RealSign::Positive => std::cmp::Ordering::Greater,
        }))
    }

    /// Compares two retained projective points. The ancestor case only adds
    /// zero radical coefficients. Divergent descendants are embedded in a
    /// transient common tower containing each positive quadratic generator.
    pub(super) fn axis_order(
        &self,
        other: &Self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<std::cmp::Ordering>>> {
        let first_field = self.denominator.field();
        if let Some(other) =
            crate::storage::require_slots(optional_recursive_image(other.lifted_to(&first_field)))?
        {
            return self.same_field_axis_order(&other, axis, policy).map(Some);
        }
        let second_field = other.denominator.field();
        if let Some(first) =
            crate::storage::require_slots(optional_recursive_image(self.lifted_to(&second_field)))?
        {
            return first.same_field_axis_order(other, axis, policy).map(Some);
        }
        let (joined, embeddings) = match first_field.joined_with(&second_field, policy)? {
            Classification::Decided(Some(joined)) => joined,
            Classification::Decided(None) => return Ok(None),
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let (Some(first), Some(second)) = (
            crate::storage::require_slots(optional_recursive_image(self.lifted_to(&joined)))?,
            crate::storage::require_slots(optional_recursive_image(
                other.embedded_to(&joined, &embeddings),
            ))?,
        ) else {
            return Ok(Some(Classification::Uncertain(
                UncertaintyReason::Unsupported,
            )));
        };
        let order = first.same_field_axis_order(&second, axis, policy)?;
        Ok(Some(order))
    }

    /// Return homogeneous x and y numerators and a common denominator for self minus other.
    /// Reuse an identical denominator handle, otherwise cross-multiply in the shared field.
    /// Preserve the first field operation failure, including denominator multiplication.
    pub(super) fn difference_numerators(
        &self,
        other: &Self,
    ) -> Result<
        (
            RecursiveQuadraticValue,
            RecursiveQuadraticValue,
            RecursiveQuadraticValue,
        ),
        UncertaintyReason,
    > {
        if self.denominator.shares_storage(&other.denominator) {
            return Ok((
                self.x.subtract(&other.x)?,
                self.y.subtract(&other.y)?,
                self.denominator.clone(),
            ));
        }
        let x = self
            .x
            .multiply(&other.denominator)?
            .subtract(&other.x.multiply(&self.denominator)?)?;
        let y = self
            .y
            .multiply(&other.denominator)?
            .subtract(&other.y.multiply(&self.denominator)?)?;
        let denominator = self.denominator.multiply(&other.denominator)?;
        Ok((x, y, denominator))
    }

    /// Form x_factor·X + y_factor·Y − value·W in the point's field. Since W is positive, its
    /// sign compares the Cartesian linear form to value. Propagate the first failed
    /// field operation.
    pub(super) fn linear_numerator(
        &self,
        x_factor: &Real,
        y_factor: &Real,
        value: &Real,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        self.x
            .scale(x_factor)?
            .add(&self.y.scale(y_factor)?)?
            .subtract(&self.denominator.scale(value)?)
    }

    /// Enclose both Cartesian coordinates, first using any correlated scalar witnesses at a
    /// precision of at least 64 fractional bits. Otherwise divide the refined numerator
    /// intervals by the shared denominator interval. Unavailable enclosures or an interval
    /// division that cannot exclude zero yield ordering uncertainty.
    pub(super) fn bounds_refined(&self, refinement_steps: usize) -> Classification<Aabb2> {
        // This point already certifies its denominator strictly positive.
        // Replay the correlated scalar coordinates before interval expansion.
        let scalar_bounds = || {
            let point = self.exact_point_with_retained_witnesses()?;
            let precision = -(refinement_steps.max(64).min(i32::MAX as usize) as i32);
            let [x_lower, x_upper] = point
                .x()
                .certified_rational_interval(precision)?
                .map(Real::new);
            let [y_lower, y_upper] = point
                .y()
                .certified_rational_interval(precision)?
                .map(Real::new);
            Some(Aabb2::new_unchecked(
                Point2::new(x_lower, y_lower),
                Point2::new(x_upper, y_upper),
            ))
        };
        if let Some(bounds) = scalar_bounds() {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-projective-bounds",
                "retained-scalar",
            );
            return Classification::Decided(bounds);
        }
        let (Some(x), Some(y), Some(denominator)) = (
            decided!(optional_enclosure(self.x.interval(refinement_steps, None))),
            decided!(optional_enclosure(self.y.interval(refinement_steps, None))),
            decided!(optional_enclosure(
                self.denominator.interval(refinement_steps, None)
            )),
        ) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        let (Some(x), Some(y)) = (x.divide(&denominator), y.divide(&denominator)) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        Classification::Decided(Aabb2::new_unchecked(
            Point2::new(x.lower, y.lower),
            Point2::new(x.upper, y.upper),
        ))
    }
}

impl BezierRecursiveQuadraticTargetEmbedding2 {
    /// Evaluate ascending powers at the target using Horner arithmetic.
    /// Stop on a failed coefficient map before consuming the next power.
    /// A missing field gives `Unsupported`. Preserve work and storage refusals.
    pub(super) fn polynomial_value(
        &self,
        coefficients: &[RecursiveQuadraticValue],
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        let mut value = self.field.constant(Real::zero())?;
        for coefficient in coefficients.iter().rev() {
            value = value
                .multiply(&self.parameter)?
                .add(&self.rebase.value(coefficient)?)?;
        }
        Ok(value)
    }
}

/// Reuses a parameter already represented in this field. This optional
/// import never adjoins a generator, rebases coefficients or projects a
/// selected root into a new scalar representation. Importing a value consumes
/// its inherited qualification and preserves any reached shared work limit.
pub(super) fn recursive_field_retained_parameter_value(
    field: &RecursiveQuadraticField,
    parameter: &CurveParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RecursiveQuadraticValue>>> {
    let selected = parameter.as_selected_fiber();
    if let Some(selected) = selected {
        selected.validate_policy(policy)?;
    }
    // An unavailable chart consumes no evidence. A successful import needs the
    // construction policy of the selected fiber and of any cached field image.
    let imported = |value: Option<RecursiveQuadraticValue>, image_policy| {
        let value = decided!(
            crate::policy::classification_after_work(Classification::Decided(value)),
            Ok
        );
        if value.is_some() {
            for retained in [
                selected.map(|root| root.data.authority.data.policy),
                image_policy,
            ]
            .into_iter()
            .flatten()
            {
                decided!(policy.consume_retained_policy(retained), Ok);
            }
        }
        Ok(Classification::Decided(value))
    };
    let retained = selected.and_then(|selected| selected.retained_bezier_parameter());
    if let Some(native) = parameter.as_bezier_parameter().or(retained.as_ref()) {
        if matches!(native, BezierParameter2::Algebraic(_)) {
            return imported(
                decided!(
                    field.retained_root_value(&bezier_parameter_root_representation(native)?),
                    Ok
                ),
                None,
            );
        }
        return imported(
            decided!(
                optional_recursive_image(
                    native
                        .scalar()
                        .ok_or(UncertaintyReason::Unsupported)
                        .and_then(|value| field.constant(value.clone()))
                ),
                Ok
            ),
            None,
        );
    }
    let projective = parameter
        .as_recursive_projective()
        .or_else(|| selected.and_then(|selected| selected.data.representations.projective.get()));
    if let Some(projective) = projective {
        projective.validate_policy(policy)?;
        return imported(
            decided!(
                optional_recursive_image(
                    projective
                        .projective_scalar()
                        .ok_or(UncertaintyReason::Unsupported)
                        .and_then(|scalar| {
                            scalar
                                .denominator
                                .is_coefficientwise_stored_one()
                                .then(|| field.lift(&scalar.numerator))
                                .ok_or(UncertaintyReason::Unsupported)?
                        })
                ),
                Ok
            ),
            Some(projective.data.policy),
        );
    }
    imported(
        decided!(
            optional_recursive_image(
                parameter
                    .scalar()
                    .ok_or(UncertaintyReason::Unsupported)
                    .and_then(|value| field.constant(value.clone()))
            ),
            Ok
        ),
        None,
    )
}

/// Transport both coordinate numerators and their shared denominator to the
/// same foreign-base embedding. Stop at the first unavailable component.
pub(super) fn foreign_embedding_projective_point(
    embedding: &RecursiveQuadraticForeignBaseEmbedding,
    point: &BezierRecursiveQuadraticProjectivePoint2,
    field: &RecursiveQuadraticField,
) -> Result<BezierRecursiveQuadraticProjectivePoint2, UncertaintyReason> {
    Ok(BezierRecursiveQuadraticProjectivePoint2 {
        x: embedding.value(&point.x, field)?,
        y: embedding.value(&point.y, field)?,
        denominator: embedding.value(&point.denominator, field)?,
    })
}

/// Forms `self - other` in the least retained common quadratic tower.
/// This is the exact comparison path for independently rebuilt contacts:
/// interval refinement can separate unequal values, but equal transformed
/// roots require their authored positive generators to be joined rather
/// than globally projected.
pub(super) fn projective_scalar_joined_projective_difference(
    scalar: &RecursiveQuadraticProjectiveScalar,
    other: &RecursiveQuadraticProjectiveScalar,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RecursiveQuadraticValue>>> {
    let first_field = scalar.denominator.field();
    let second_field = other.denominator.field();
    let Some(first_zero) = decided!(
        optional_recursive_image(first_field.constant(Real::zero())),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    let first = BezierRecursiveQuadraticProjectivePoint2 {
        x: scalar.numerator.clone(),
        y: first_zero,
        denominator: scalar.denominator.clone(),
    };
    let Some(second_zero) = decided!(
        optional_recursive_image(second_field.constant(Real::zero())),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    let second = BezierRecursiveQuadraticProjectivePoint2 {
        x: other.numerator.clone(),
        y: second_zero,
        denominator: other.denominator.clone(),
    };
    let joined = match first.joined_pair(&second, policy)? {
        Classification::Decided(Some(joined)) => joined,
        Classification::Decided(None) => {
            let (first_base, _) = first_field.base_and_extension_path();
            let Some(second) = decided!(
                optional_recursive_image(second.rebased_to_equivalent_base(first_base)),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            match first.joined_pair(&second, policy)? {
                Classification::Decided(Some(joined)) => joined,
                Classification::Decided(None) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let (_, first, second) = joined;
    let Some(second_product) = decided!(
        optional_recursive_image(second.x.multiply(&first.denominator)),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    let Some(difference) = decided!(
        optional_recursive_image(
            first
                .x
                .multiply(&second.denominator)
                .and_then(|first| first.subtract(&second_product))
        ),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    Ok(Classification::Decided(Some(difference)))
}

/// General common-field comparison when the two towers were rebuilt over
/// different dense base allocations (for example after an exact
/// similarity). The merge imports each already-selected positive base
/// root and extension; it does not choose a new algebraic sheet.
/// Check the work scope before constructing the combined base.
pub(super) fn projective_scalar_merged_projective_difference(
    scalar: &RecursiveQuadraticProjectiveScalar,
    other: &RecursiveQuadraticProjectiveScalar,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RecursiveQuadraticValue>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let first_field = scalar.denominator.field();
    let second_field = other.denominator.field();
    let first = BezierRecursiveQuadraticProjectivePoint2 {
        x: scalar.numerator.clone(),
        y: decided!(Classification::from(first_field.constant(Real::zero())), Ok),
        denominator: scalar.denominator.clone(),
    };
    let second = BezierRecursiveQuadraticProjectivePoint2 {
        x: other.numerator.clone(),
        y: decided!(
            Classification::from(second_field.constant(Real::zero())),
            Ok
        ),
        denominator: other.denominator.clone(),
    };
    let (_, mut first, second) =
        match recursive_merge_projective_point_fields(&first_field, &[first], &second, policy)? {
            Classification::Decided(Some(merged)) => merged,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
    let first = first
        .pop()
        .expect("one recursive scalar merge preserves its first operand");
    let difference = first.x.multiply(&second.denominator).and_then(|value| {
        second
            .x
            .multiply(&first.denominator)
            .and_then(|other| value.subtract(&other))
    });
    Ok(optional_recursive_image(difference))
}
