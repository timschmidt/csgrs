//! A selected zero of an unsquared chord–parallel incidence and its
//! fractional linear images. Each selection owns a refinement history.
//! Shared work denial blocks sign, order, promotion and chart queries,
//! including shortcuts on cached or collapsed brackets.

use super::*;

impl BezierRecursiveMonotoneParameter2 {
    /// The refinement state is created once per isolated contact. Mapped
    /// views and refinements share it. One equation can have many such
    /// contacts, and separate selections may still be equal by value.
    pub(super) fn shares_selection(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.refinement_cache, &other.refinement_cache)
    }

    /// Order two maps of this same selected contact. Both denominators
    /// are positive on the source bracket, so N₁D₂−N₂D₁ has the sign
    /// of the image difference. Keep all three coefficients inline,
    /// including a cancelled quadratic term. The source sign query
    /// owns any refinement, promotion or approximate terminal.
    pub(super) fn compare_images(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        debug_assert!(self.shares_selection(other));
        let product = |n: &[Real; 2], d: &[Real; 2]| {
            [&n[0] * &d[0], &n[0] * &d[1] + &n[1] * &d[0], &n[1] * &d[1]]
        };
        let [a, b, c] = product(&self.map_numerator, &other.map_denominator);
        let [d, e, f] = product(&other.map_numerator, &self.map_denominator);
        Ok(self
            .source_polynomial_sign(&[a - d, b - e, c - f], policy)?
            .map(crate::classify::sign_order))
    }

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
        crate::policy::classify_result_with_work(|| {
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
            let composed = crate::bezier_power::projective_pullback(
                coefficients,
                &self.map_numerator,
                &self.map_denominator,
            )?;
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
        })
    }

    /// Borrow the source point after bisection collapsed both bracket ends
    /// onto a certified zero of the incidence relation.
    pub(super) fn exact_source_value(&self) -> Option<&Real> {
        (self.source_lower_sign == RealSign::Zero && self.source_upper_sign == RealSign::Zero)
            .then_some(&self.source_lower)
    }

    /// Evaluate the retained numerator and denominator at a source parameter.
    /// Scalar division propagates its domain or nonzero-proof error.
    fn map_value(&self, source: &Real) -> CurveResult<Real> {
        let numerator = &self.map_numerator[0] + &self.map_numerator[1] * source;
        let denominator = &self.map_denominator[0] + &self.map_denominator[1] * source;
        Ok((numerator / denominator)?)
    }

    /// Sign the Möbius determinant under strict policy. On the pole-free
    /// source bracket this also signs the derivative, whose denominator is squared.
    fn map_derivative_sign(&self) -> Option<RealSign> {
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
    pub(in crate::bezier_offset) fn prepared_interval_system(
        &self,
    ) -> Classification<Option<triomphe::Arc<BezierRecursiveProjectiveChordParallelIntervalSystem2>>>
    {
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
                return Classification::Decided(Some(system.clone()));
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
        let prepared = match prepared {
            Classification::Decided(Some(system)) => match crate::storage::share(system) {
                Ok(owner) => Classification::Decided(Some(owner)),
                Err(error) => crate::policy::projection_failure(error),
            },
            Classification::Decided(None) => Classification::Decided(None),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        };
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
        cache.interval_system = prepared;
        Classification::Decided(cache.interval_system.clone())
    }

    /// Bisect a proper source bracket at the cost of one refinement unit plus
    /// any coefficient work. A certified midpoint zero collapses the bracket.
    /// An interrupted preparation or unresolved incidence leaves it untouched.
    fn refine_once(&mut self, policy: &CurveContext) -> CurveResult<Classification<()>> {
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
        decided!(crate::policy::poll_work(), Ok);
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
        decided!(crate::policy::poll_work(), Ok);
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
        decided!(crate::policy::poll_work(), Ok);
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
    fn source_order_to_real(
        &self,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        crate::policy::classify_result_with_work(|| {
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
                policy
                    .strict_predicate_pass(|| self.system.incidence_sign_at_real(value, policy))?,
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
        })
    }

    /// Compare the mapped parameter with a scalar using the positive denominator
    /// established at composition. A constant difference needs only its sign;
    /// otherwise compare the source parameter with the pulled-back threshold.
    pub(super) fn order_to_real(
        &self,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        crate::policy::classify_result_with_work(|| {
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
                    Some(RealSign::Positive) => {
                        Classification::Decided(std::cmp::Ordering::Greater)
                    }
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
        })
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
        crate::policy::classify_result_with_work(|| {
            let compose = |outer: &[Real; 2]| {
                [
                    &outer[0] * &self.map_denominator[0] + &outer[1] * &self.map_numerator[0],
                    &outer[0] * &self.map_denominator[1] + &outer[1] * &self.map_numerator[1],
                ]
            };
            let mut mapped = Self {
                system: self.system.clone(),
                side_chord: self.side_chord.clone(),
                side_parallel: self.side_parallel.clone(),
                source_lower: self.source_lower.clone(),
                source_upper: self.source_upper.clone(),
                source_lower_sign: self.source_lower_sign,
                source_upper_sign: self.source_upper_sign,
                source_refinement_steps: self.source_refinement_steps,
                refinement_cache: self.refinement_cache.clone(),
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
        })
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
        crate::policy::classify_result_with_work(|| {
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
        })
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
        crate::policy::classify_result_with_work(|| {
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
        })
    }

    /// Reuse a known scalar or select the source incidence root inside its
    /// retained strict interval before applying the parameter map.
    pub(super) fn promoted_source_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        crate::policy::classify_result_with_work(|| {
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
        })
    }

    /// Map an exact scalar directly or transport an algebraic selection on its
    /// pole-free branch. A certified pole, unresolved predicate and denied
    /// refinement retain their distinct uncertainty reasons.
    pub(super) fn promoted_mapped_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        crate::policy::classify_result_with_work(|| {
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
        })
    }
}

impl BezierRecursiveProjectiveParameter2 {
    /// Retain a caller-certified monotone incidence interval with its original
    /// chord, parallel and identity parameter map. Require strictly ordered bounds
    /// and opposite nonzero endpoint signs before allocating a distinct
    /// refinement state for this selection. Sharing the system does not
    /// identify a root. All owners must be available before publication.
    pub(in crate::bezier_offset) fn new_monotone(
        system: triomphe::Arc<BezierRecursiveProjectiveChordParallelSystem2>,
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
        let refinement_cache =
            crate::storage::share(Mutex::new(BezierRecursiveMonotoneRefinementCache2 {
                source_lower: source_lower.clone(),
                source_upper: source_upper.clone(),
                source_lower_sign,
                source_upper_sign,
                steps: 0,
                interval_system: None,
                interval_system_attempted: false,
            }))?;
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
        Ok(Classification::Decided(Self::from_data(
            BezierRecursiveProjectiveParameterData2 {
                projection: crate::storage::share(BezierRecursiveParameterProjection2::default())?,
                authority: BezierRecursiveProjectiveParameterAuthority2::Monotone(authority),
                lower: source_lower,
                upper: source_upper,
                refinement_steps: 0,
                identity: None,
                line_branch: 0,
                policy: policy.retained_object_policy(),
            },
        )?))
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
        Ok(Classification::Decided(Self::from_data(
            BezierRecursiveProjectiveParameterData2 {
                projection: crate::storage::share(BezierRecursiveParameterProjection2::default())?,
                authority: BezierRecursiveProjectiveParameterAuthority2::Monotone(authority),
                lower,
                upper,
                refinement_steps,
                identity: None,
                line_branch: 0,
                policy: policy.retained_object_policy(),
            },
        )?))
    }
}
