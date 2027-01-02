//! Exact points on analytic parallels: evaluation, coordinates, bounds,
//! equality and order against other retained point evidence.

use super::*;
use crate::policy::{decided_after_work, optional_predicate};

impl BezierAnalyticParallelPoint2 {
    /// Admit both the frame construction and its selected scalar before
    /// any decision, including storage identity and warm cache reads.
    /// The root may have been selected in an earlier observation.
    pub(crate) fn consume_policy(&self, policy: &CurveContext) -> Classification<()> {
        decided!(decided_after_work(()));
        decided!(policy.consume_retained_policy(self.data.policy));
        match &self.data.parameter {
            BezierAnalyticParallelPointParameter2::Bezier(_) => Classification::Decided(()),
            BezierAnalyticParallelPointParameter2::SelectedFiber(parameter) => {
                parameter.data.authority.consume_policy(policy)
            }
            BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) => {
                policy.consume_retained_policy(parameter.data.policy)
            }
        }
    }

    /// The original source evaluation, without a replacement tangent frame,
    /// tangent displacement or translation. Only certified constructions can
    /// supply identities that will later be replayed under a strict policy.
    pub(crate) fn native_parallel_evaluation(&self) -> Option<(&BezierParallel2, CurveParameter2)> {
        if !self.consume_policy(&CurveContext::STRICT).is_decided()
            || self.data.frame_tangent.is_some()
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_x.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_y.zero_status() != ZeroKnowledge::Zero
        {
            return None;
        }
        Some((&self.data.parallel, self.data.parameter.curve_parameter()))
    }

    /// Classifies this point against an exact analytic tangent segment without
    /// materializing either tangent endpoint.
    ///
    /// If `Q` is the tangent parameter and `P` is this point, the oriented
    /// side is the sign of `cross(H(Q), P-Q)`, adjusted by the signed tangent
    /// displacement that orients the segment.  Independently refined exact
    /// enclosures preserve both retained parameter sheets and are normally
    /// far smaller than joining their recursive Cartesian point towers.
    pub(in crate::bezier_offset) fn oriented_side_to_analytic_tangent_chord(
        &self,
        chord: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> CurveResult<Option<crate::classify::LineSide>> {
        if !self.consume_policy(policy).is_decided() {
            return Ok(None);
        }
        let support = chord.retained_support();
        let (
            CurvePoint2(CurvePointData2::AnalyticParallel(start)),
            CurvePoint2(CurvePointData2::AnalyticParallel(end)),
        ) = (support.start(), support.end())
        else {
            return Ok(None);
        };
        if start.data.parallel != end.data.parallel
            || start.data.parameter != end.data.parameter
            || start.data.frame_tangent != end.data.frame_tangent
            || start.data.translation_x != end.data.translation_x
            || start.data.translation_y != end.data.translation_y
            || !start.consume_policy(policy).is_decided()
            || !end.consume_policy(policy).is_decided()
        {
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
                eprintln!(
                    "analytic tangent structural rejection endpoints=({},{},{},{},{}) point=(true,{},{},{},{}) policies=({},{}) tangent=({:?},{:?},{:?})",
                    start.data.parallel == end.data.parallel,
                    start.data.parameter == end.data.parameter,
                    start.data.frame_tangent == end.data.frame_tangent,
                    start.data.translation_x == end.data.translation_x,
                    start.data.translation_y == end.data.translation_y,
                    self.data.frame_tangent == start.data.frame_tangent,
                    self.data.tangent_distance == start.data.tangent_distance,
                    self.data.translation_x == start.data.translation_x,
                    self.data.translation_y == start.data.translation_y,
                    policy.accepts_retained_policy(start.data.policy),
                    policy.accepts_retained_policy(end.data.policy),
                    self.data.tangent_distance.zero_status(),
                    start.data.tangent_distance.zero_status(),
                    real_sign(
                        &(&self.data.tangent_distance - &start.data.tangent_distance),
                        &CurveContext::STRICT,
                    ),
                );
            }
            return Ok(None);
        }
        let tangent_displacement = &end.data.tangent_distance - &start.data.tangent_distance;
        let Some(tangent_displacement_sign @ (RealSign::Positive | RealSign::Negative)) =
            real_sign(&tangent_displacement, &CurveContext::STRICT)
        else {
            return Ok(None);
        };
        if self == start {
            return Ok(Some(crate::classify::LineSide::On));
        }
        let (point_tangent_x_coefficients, point_tangent_y_coefficients) =
            self.frame_tangent_power_basis()?;
        let (tangent_x_coefficients, tangent_y_coefficients) = start.frame_tangent_power_basis()?;
        let point_source = self.data.parallel.source_power_basis()?;
        let tangent_source = start.data.parallel.source_power_basis()?;
        let unit_weight = [Real::one()];
        let point_weight_coefficients = point_source.weight.unwrap_or(&unit_weight);
        let tangent_weight_coefficients = tangent_source.weight.unwrap_or(&unit_weight);
        let strict = &CurveContext::STRICT;
        let oriented_side = |mut sign| {
            sign = product_sign(sign, tangent_displacement_sign);
            if chord.retained_support_orientation_is_reversed() {
                sign = product_sign(sign, RealSign::Negative);
            }
            crate::classify::LineSide::from_real_sign(sign)
        };
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            if policy.has_bounded_exact_predicate_budget() && refinement_steps > 8 {
                break;
            }
            let Some(parameter) = start
                .data
                .parameter
                .tangent_parameter_interval(refinement_steps, policy)?
            else {
                continue;
            };
            let Some(point_parameter) = self
                .data
                .parameter
                .tangent_parameter_interval(refinement_steps, policy)?
            else {
                continue;
            };
            let evaluate = |coefficients: &[Real], parameter| {
                RealInterval::evaluate_power_basis(coefficients, parameter)
            };
            let correlated_incidence = (|| {
                /// Evaluate one enclosure once. On failure leave the correlated
                /// calculation for the box filter. Tests can log the failed stage
                /// at the last refinement depth.
                macro_rules! interval_or_none {
                    ($stage:literal, $value:expr) => {{
                        let value = $value;
                        #[cfg(test)]
                        if value.is_none()
                            && refinement_steps == 512
                            && std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some()
                        {
                            eprintln!("same-parallel correlated failure={}", $stage);
                        }
                        value?
                    }};
                }
                let point_tangent_x = interval_or_none!(
                    "point-tangent-x",
                    evaluate(point_tangent_x_coefficients, &point_parameter)
                );
                let point_tangent_y = interval_or_none!(
                    "point-tangent-y",
                    evaluate(point_tangent_y_coefficients, &point_parameter)
                );
                let tangent_x =
                    interval_or_none!("tangent-x", evaluate(tangent_x_coefficients, &parameter));
                let tangent_y =
                    interval_or_none!("tangent-y", evaluate(tangent_y_coefficients, &parameter));
                let point_speed_squared =
                    interval_or_none!("point-speed-x-square", point_tangent_x.square()).add(
                        &interval_or_none!("point-speed-y-square", point_tangent_y.square()),
                    );
                let point_speed = interval_or_none!(
                    "point-speed-root",
                    point_speed_squared.nonnegative_square_root(None)
                );
                let tangent_speed_squared =
                    interval_or_none!("tangent-speed-x-square", tangent_x.square()).add(
                        &interval_or_none!("tangent-speed-y-square", tangent_y.square()),
                    );
                let tangent_speed = interval_or_none!(
                    "tangent-speed-root",
                    tangent_speed_squared.nonnegative_square_root(None)
                );
                let point_weight = interval_or_none!(
                    "point-weight",
                    evaluate(point_weight_coefficients, &point_parameter)
                );
                let tangent_weight = interval_or_none!(
                    "tangent-weight",
                    evaluate(tangent_weight_coefficients, &parameter)
                );
                let point_x_numerator = interval_or_none!(
                    "point-x-numerator",
                    evaluate(point_source.x_numerator, &point_parameter)
                );
                let point_x =
                    interval_or_none!("point-x-divide", point_x_numerator.divide(&point_weight));
                let point_y_numerator = interval_or_none!(
                    "point-y-numerator",
                    evaluate(point_source.y_numerator, &point_parameter)
                );
                let point_y =
                    interval_or_none!("point-y-divide", point_y_numerator.divide(&point_weight));
                let tangent_x_numerator = interval_or_none!(
                    "tangent-x-numerator",
                    evaluate(tangent_source.x_numerator, &parameter)
                );
                let tangent_x_coordinate = interval_or_none!(
                    "tangent-x-divide",
                    tangent_x_numerator.divide(&tangent_weight)
                );
                let tangent_y_numerator = interval_or_none!(
                    "tangent-y-numerator",
                    evaluate(tangent_source.y_numerator, &parameter)
                );
                let tangent_y_coordinate = interval_or_none!(
                    "tangent-y-divide",
                    tangent_y_numerator.divide(&tangent_weight)
                );
                let delta_x = point_x.subtract(&tangent_x_coordinate);
                let delta_y = point_y.subtract(&tangent_y_coordinate);
                let source_incidence =
                    interval_or_none!("source-incidence-x", tangent_x.multiply(&delta_y)).subtract(
                        &interval_or_none!("source-incidence-y", tangent_y.multiply(&delta_x)),
                    );
                let tangent_cross =
                    interval_or_none!("tangent-cross-x", tangent_x.multiply(&point_tangent_y))
                        .subtract(&interval_or_none!(
                            "tangent-cross-y",
                            tangent_y.multiply(&point_tangent_x)
                        ));
                let tangent_dot =
                    interval_or_none!("tangent-dot-x", tangent_x.multiply(&point_tangent_x)).add(
                        &interval_or_none!("tangent-dot-y", tangent_y.multiply(&point_tangent_y)),
                    );
                let speed_product =
                    interval_or_none!("speed-product", tangent_speed.multiply(&point_speed));
                let dot_plus_speed = tangent_dot.add(&speed_product);
                let normal_difference =
                    if compare_reals(&dot_plus_speed.lower, &Real::zero(), strict)
                        == Some(std::cmp::Ordering::Greater)
                    {
                        let squared_cross =
                            interval_or_none!("cross-square", tangent_cross.square());
                        let denominator = interval_or_none!(
                            "normal-denominator",
                            dot_plus_speed.multiply(&point_speed)
                        );
                        let quotient = interval_or_none!(
                            "normal-quotient",
                            squared_cross.divide(&denominator)
                        );
                        RealInterval {
                            lower: -quotient.upper,
                            upper: -quotient.lower,
                        }
                    } else {
                        interval_or_none!("normal-direct-divide", tangent_dot.divide(&point_speed))
                            .subtract(&tangent_speed)
                    };
                let exact = |value: &Real| RealInterval {
                    lower: value.clone(),
                    upper: value.clone(),
                };
                let normal_difference = interval_or_none!(
                    "normal-scale",
                    normal_difference.multiply(&exact(self.data.parallel.distance()))
                );
                let normal_distance_delta =
                    self.data.parallel.distance() - start.data.parallel.distance();
                let normal_delta = interval_or_none!(
                    "normal-delta-scale",
                    tangent_speed.multiply(&exact(&normal_distance_delta))
                );
                let tangent_over_speed =
                    interval_or_none!("tangent-divide", tangent_cross.divide(&point_speed));
                let tangent = interval_or_none!(
                    "tangent-scale",
                    tangent_over_speed.multiply(&exact(&self.data.tangent_distance))
                );
                let translation_x = &self.data.translation_x - &start.data.translation_x;
                let translation_y = &self.data.translation_y - &start.data.translation_y;
                let translation =
                    interval_or_none!("translation-x", tangent_x.multiply(&exact(&translation_y)))
                        .subtract(&interval_or_none!(
                            "translation-y",
                            tangent_y.multiply(&exact(&translation_x))
                        ));
                Some(
                    source_incidence
                        .add(&normal_difference)
                        .add(&normal_delta)
                        .add(&tangent)
                        .add(&translation),
                )
            })();
            #[cfg(test)]
            if refinement_steps == 512
                && std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some()
            {
                eprintln!(
                    "same-parallel correlated incidence={:?}",
                    correlated_incidence.as_ref().map(|incidence| (
                        incidence.lower.to_f64_lossy(),
                        incidence.upper.to_f64_lossy(),
                        compare_reals(&incidence.lower, &Real::zero(), strict),
                        compare_reals(&incidence.upper, &Real::zero(), strict),
                    )),
                );
            }
            if let Some(incidence) = correlated_incidence {
                let sign = if compare_reals(&incidence.lower, &Real::zero(), strict)
                    == Some(std::cmp::Ordering::Greater)
                {
                    Some(RealSign::Positive)
                } else if compare_reals(&incidence.upper, &Real::zero(), strict)
                    == Some(std::cmp::Ordering::Less)
                {
                    Some(RealSign::Negative)
                } else {
                    None
                };
                if let Some(sign) = sign {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-chord-side-kernel",
                        "same-parallel-analytic-tangent-correlated-interval",
                    );
                    return Ok(Some(oriented_side(sign)));
                }
            }
            let (Classification::Decided(point), Classification::Decided(origin)) = (
                self.conservative_bounds_refined(refinement_steps, policy),
                start.conservative_bounds_refined(refinement_steps, policy),
            ) else {
                continue;
            };
            let Some(tangent_x) =
                RealInterval::evaluate_power_basis(tangent_x_coefficients, &parameter)
            else {
                continue;
            };
            let Some(tangent_y) =
                RealInterval::evaluate_power_basis(tangent_y_coefficients, &parameter)
            else {
                continue;
            };
            let delta_x = real_interval_from_axis(&point, Axis2::X)
                .subtract(&real_interval_from_axis(&origin, Axis2::X));
            let delta_y = real_interval_from_axis(&point, Axis2::Y)
                .subtract(&real_interval_from_axis(&origin, Axis2::Y));
            let Some(cross) = tangent_x.multiply(&delta_y).and_then(|first| {
                tangent_y
                    .multiply(&delta_x)
                    .map(|second| first.subtract(&second))
            }) else {
                continue;
            };
            let mut sign = if compare_reals(&cross.lower, &Real::zero(), strict)
                == Some(std::cmp::Ordering::Greater)
            {
                Some(RealSign::Positive)
            } else if compare_reals(&cross.upper, &Real::zero(), strict)
                == Some(std::cmp::Ordering::Less)
            {
                Some(RealSign::Negative)
            } else {
                None
            };
            if let Some(sign) = sign.take() {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-side-kernel",
                    "same-parallel-analytic-tangent-interval",
                );
                return Ok(Some(oriented_side(sign)));
            }
        }
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
            let bounds = |parameter: &BezierAnalyticParallelPointParameter2| {
                parameter
                    .tangent_parameter_interval(512, policy)
                    .map(|bounds| bounds.map(|b| (b.lower.to_f64_lossy(), b.upper.to_f64_lossy())))
            };
            eprintln!(
                "same-parallel tangent interval unresolved point={:?} tangent={:?} distance={:?}",
                bounds(&self.data.parameter)?,
                bounds(&start.data.parameter)?,
                self.data.parallel.distance().to_f64_lossy(),
            );
        }
        Ok(None)
    }

    /// Signs an authored chord/rational contact after both carriers receive
    /// equal-magnitude left-normal offsets.
    ///
    /// At the retained source contact `P`, let `u` be the chord unit tangent
    /// and `v` the analytic unit tangent. The displaced point and displaced
    /// chord have incidence
    ///
    /// `cross(u, (P + dp left(v)) - (P + dc left(u)))`
    /// `= dp dot(u, v) - dc`.
    ///
    /// A retained nonzero tangent cross proves `-1 < dot(u, v) < 1`. When
    /// `dc = ±dp`, the complete incidence therefore has sign `-dc`. This
    /// covers the opposite distance convention introduced by a reversed
    /// boundary traversal without constructing a coordinate, speed radical,
    /// or projected incidence polynomial.
    pub(in crate::bezier_offset) fn equal_normal_offset_contact_oriented_side_to_chord(
        &self,
        chord: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> CurveResult<Option<crate::classify::LineSide>> {
        if !self.consume_policy(policy).is_decided()
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
        {
            return Ok(None);
        }
        let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
        else {
            return Ok(None);
        };
        let Some(BezierRecursiveProjectiveParameterIdentity2::ChordRationalTangent(identity)) =
            parameter.data.identity.as_deref()
        else {
            return Ok(None);
        };
        let BezierParallelSource2::Rational(source) = self.data.parallel.source() else {
            return Ok(None);
        };
        let Some(support) = chord_parallel_support_source(chord, policy)? else {
            return Ok(None);
        };
        let parallel_distance = self.data.parallel.distance();
        let same_distance =
            compare_reals(&support.distance, parallel_distance, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Equal);
        let opposite_distance = compare_reals(
            &support.distance,
            &(-parallel_distance.clone()),
            &CurveContext::STRICT,
        ) == Some(std::cmp::Ordering::Equal);
        if source != &identity.source
            || identity.tangent_cross_sign == RealSign::Zero
            || support.direction != BezierAlgebraicChordUnitDisplacement2::LeftNormal
            || !identity.chord.shares_retained_support(&support.source)
            || (!same_distance && !opposite_distance)
            || compare_reals(
                &support.translation_x,
                &self.data.translation_x,
                &CurveContext::STRICT,
            ) != Some(std::cmp::Ordering::Equal)
            || compare_reals(
                &support.translation_y,
                &self.data.translation_y,
                &CurveContext::STRICT,
            ) != Some(std::cmp::Ordering::Equal)
        {
            return Ok(None);
        }
        let Some(reversed) = support.source.shared_tangent_orientation(chord) else {
            return Ok(None);
        };
        let Some(mut sign) = real_sign(&support.distance, &CurveContext::STRICT) else {
            return Ok(None);
        };
        sign = product_sign(sign, RealSign::Negative);
        if reversed {
            sign = product_sign(sign, RealSign::Negative);
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-side-kernel",
            "equal-normal-offset-contact",
        );
        Ok(Some(crate::classify::LineSide::from_real_sign(sign)))
    }

    /// Returns whether this zero-displacement point is the retained root of
    /// the exact incidence between `chord` and its analytic parallel.  The
    /// monotone parameter owns that construction equation, so replaying it as
    /// endpoint boxes would only rediscover an authored zero.
    pub(in crate::bezier_offset) fn certifies_monotone_chord_incidence(
        &self,
        chord: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> CurveResult<bool> {
        if !self.consume_policy(policy).is_decided()
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_x.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_y.zero_status() != ZeroKnowledge::Zero
        {
            return Ok(false);
        }
        let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
        else {
            return Ok(false);
        };
        let Some(authority) = parameter.monotone_authority() else {
            return Ok(false);
        };
        if authority.side_parallel != self.data.parallel {
            return Ok(false);
        }
        if authority.side_chord.shares_retained_support(chord) {
            return Ok(true);
        }
        Ok(false)
    }

    /// Classifies this retained parameter's point against another chord using
    /// its unsquared incidence equation and local parameter evidence. Native
    /// field replay precedes deep independent interval refinement.
    /// A terminal on-line decision requires an admitted finite source,
    /// a regular displaced frame and an enclosure containing zero.
    /// Missing geometric evidence permits another proof. Work and storage
    /// refusals stop the query before fallback or an approximate terminal.
    pub(in crate::bezier_offset) fn retained_parameter_oriented_side_to_chord(
        &self,
        chord: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> CurveResult<Option<crate::classify::LineSide>> {
        use crate::policy::{optional_specialization, require_projection};
        if !admit_optional_projection(self.consume_policy(policy))?
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_x.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_y.zero_status() != ZeroKnowledge::Zero
        {
            return Ok(None);
        }
        if let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
            && parameter
                .monotone_authority()
                .is_some_and(|authority| authority.side_parallel != self.data.parallel)
        {
            return Ok(None);
        }
        if let Some(direction) = chord.certified_axis_direction() {
            let point = CurvePoint2::from(self.clone());
            if let Some(side) = chord.axis_oriented_side(&point, direction, policy)
                && let Some(side) = require_projection(optional_predicate(side))?
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-side-kernel",
                    "monotone-axis-coordinate",
                );
                return Ok(Some(side));
            }
        }
        if let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
            && let Some(authority) = parameter.monotone_authority()
        {
            // The retained point lies on `authority.side_chord`. If that
            // authored support and the query share an endpoint, its side is
            // purely the signed tangent cross times the point's exact support
            // displacement from that endpoint. This is the affine
            // line identity
            //
            //   cross(Q, P - E) = lambda * cross(Q, A),
            //
            // and avoids rebuilding the query's independently retained
            // endpoint fields merely to replay the same incidence.
            let query = chord.retained_support();
            let authored = authority.side_chord.retained_support();
            let shared_endpoint = [query.start(), query.end()]
                .into_iter()
                .enumerate()
                .find_map(|(query_at_end, query_point)| {
                    [authored.start(), authored.end()]
                        .into_iter()
                        .enumerate()
                        .find_map(|(authored_at_end, authored_point)| {
                            (query_point.shares_storage(authored_point)
                                || query_point == authored_point)
                                .then_some((query_at_end != 0, authored_at_end != 0))
                        })
                });
            if let Some((query_at_end, authored_at_end)) = shared_endpoint {
                let point = CurvePoint2::from(self.clone());
                let point_parameter =
                    authored.parameter_at_certified_support_point(point, policy)?;
                let endpoint_parameter = if authored_at_end {
                    authored.end_parameter()
                } else {
                    authored.start_parameter()
                };
                let displacement_order = policy.strict_predicate_pass(|| {
                    point_parameter.cmp_by_refinement(&endpoint_parameter, policy)
                })?;
                #[cfg(test)]
                if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
                    eprintln!(
                        "monotone shared endpoint displacement query-end={query_at_end} authored-end={authored_at_end} order={displacement_order:?}"
                    );
                }
                let displacement_sign =
                    match require_projection(optional_predicate(displacement_order))? {
                        Some(std::cmp::Ordering::Equal) => {
                            return Ok(Some(crate::classify::LineSide::On));
                        }
                        Some(std::cmp::Ordering::Less) => Some(RealSign::Negative),
                        Some(std::cmp::Ordering::Greater) => Some(RealSign::Positive),
                        None => None,
                    };
                if let Some(displacement_sign) = displacement_sign {
                    let query_other = if query_at_end {
                        query.start()
                    } else {
                        query.end()
                    };
                    let procedural_cross = policy.strict_predicate_pass(|| {
                        authored.retained_procedural_point_side(query_other, policy)
                    })?;
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
                        eprintln!("monotone shared endpoint procedural side={procedural_cross:?}");
                    }
                    let cross = if let Some(side) = procedural_cross {
                        let side_sign = match side {
                            crate::classify::LineSide::Left => RealSign::Positive,
                            crate::classify::LineSide::On => RealSign::Zero,
                            crate::classify::LineSide::Right => RealSign::Negative,
                        };
                        // `side_sign = cross(A, Q_other - E)`. If E is the
                        // query start then `Q = Q_other - E`; if it is the
                        // query end then `Q = E - Q_other`.
                        Classification::Decided(if query_at_end {
                            side_sign
                        } else {
                            product_sign(side_sign, RealSign::Negative)
                        })
                    } else {
                        match query.tangent_cross_sign_with_shared_endpoint(authored, policy) {
                            Some(cross) => policy.strict_predicate_pass(|| cross)?,
                            None => policy.strict_predicate_pass(|| {
                                query.tangent_cross_sign(authored, policy)
                            })?,
                        }
                    };
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
                        eprintln!("monotone shared endpoint cross={cross:?}");
                    }
                    if let Some(cross) = require_projection(optional_predicate(cross))? {
                        let mut side = crate::classify::LineSide::from_real_sign(product_sign(
                            cross,
                            displacement_sign,
                        ));
                        if chord.retained_support_orientation_is_reversed() {
                            side = match side {
                                crate::classify::LineSide::Left => crate::classify::LineSide::Right,
                                crate::classify::LineSide::Right => crate::classify::LineSide::Left,
                                crate::classify::LineSide::On => crate::classify::LineSide::On,
                            };
                        }
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "algebraic-chord-side-kernel",
                            "monotone-shared-endpoint-affine-sign",
                        );
                        return Ok(Some(side));
                    }
                }
            }
        }
        let support = chord.retained_support();
        let Some(system) = require_projection(optional_specialization(
            policy.strict_predicate_pass(|| {
                support.recursive_projective_parallel_system_with_frame(
                    &self.data.parallel,
                    self.data.frame_tangent.as_deref(),
                    false,
                    policy,
                )
            })?,
        ))?
        else {
            return Ok(None);
        };
        let to_side = |mut sign, _lane: &'static str| {
            if chord.retained_support_orientation_is_reversed() {
                sign = product_sign(sign, RealSign::Negative);
            }
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record("hypercurve", "algebraic-chord-side-kernel", _lane);
            crate::classify::LineSide::from_real_sign(sign)
        };
        if let BezierAnalyticParallelPointParameter2::Bezier(parameter) = &self.data.parameter {
            let Some(evaluation) = require_projection(optional_specialization(
                policy.strict_predicate_pass(|| system.candidate_evaluation(parameter, policy))?,
            ))?
            else {
                return Ok(None);
            };
            let sign =
                require_projection(optional_predicate(policy.strict_predicate_pass(|| {
                    system.expression_sign(&system.incidence, &evaluation, policy)
                })?))?;
            return Ok(sign.map(|sign| to_side(sign, "retained-bezier-incidence-sign")));
        }
        let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
        else {
            return Ok(None);
        };
        let native_side = || {
            policy.strict_predicate_pass(|| {
                system.incidence_sign_at_recursive_parameter(parameter, policy)
            })
        };
        let mut terminal_overlap = false;
        let mut refined = parameter.clone();
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            if refinement_steps == 16 {
                if let Some(sign) = require_projection(optional_predicate(
                    policy.bounded_exact_predicate_pass(native_side)?,
                ))? {
                    return Ok(Some(to_side(sign, "retained-recursive-incidence-sign")));
                }
                if policy.has_bounded_exact_predicate_budget() {
                    return Ok(None);
                }
            }
            let Some(next) = require_projection(optional_predicate(
                policy.strict_predicate_pass(|| refined.refined(refinement_steps, policy))?,
            ))?
            else {
                continue;
            };
            refined = next;
            let parameter_interval = RealInterval {
                lower: refined.data.lower.clone(),
                upper: refined.data.upper.clone(),
            };
            let coefficient_bits = refinement_steps.max(64).min(i32::MAX as usize) as i32;
            match system.oriented_incidence_interval_sign(
                &parameter_interval,
                refinement_steps,
                -coefficient_bits,
            ) {
                Classification::Decided(Some(sign)) => {
                    return Ok(Some(to_side(sign, "retained-monotone-incidence-interval")));
                }
                Classification::Decided(None) => terminal_overlap = refinement_steps == 512,
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Err(CurveError::Blocked { reason });
                }
                Classification::Uncertain(_) => {}
            }
        }
        if let Some(sign) = require_projection(optional_predicate(native_side()?))? {
            return Ok(Some(to_side(sign, "retained-recursive-incidence-sign")));
        }
        if terminal_overlap && policy.permits_approximate_512() {
            policy.observe_approximate_512();
            return Ok(Some(crate::classify::LineSide::On));
        }
        Ok(None)
    }

    /// Returns the orientation of a displacement in one retained tangent
    /// frame. Different anchors or normal sheets cannot share this proof.
    pub(in crate::bezier_offset) fn shared_tangent_displacement_sign(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Option<Classification<RealSign>> {
        if self.data.parallel != other.data.parallel
            || self.data.parameter != other.data.parameter
            || self.data.frame_tangent != other.data.frame_tangent
            || self.data.translation_x != other.data.translation_x
            || self.data.translation_y != other.data.translation_y
            || !policy.accepts_retained_policy(self.data.policy)
            || !policy.accepts_retained_policy(other.data.policy)
        {
            return None;
        }
        for point in [self, other] {
            if let Classification::Uncertain(reason) = point.consume_policy(policy) {
                return Some(Classification::Uncertain(reason));
            }
        }
        let displacement = &other.data.tangent_distance - &self.data.tangent_distance;
        match real_sign(&displacement, &CurveContext::STRICT) {
            Some(sign @ (RealSign::Negative | RealSign::Positive)) => {
                Some(Classification::Decided(sign))
            }
            Some(RealSign::Zero) => None,
            None => Some(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }

    /// Signs a linear form of the exact displacement from `self` to `other`
    /// when both points were authored in one retained unit-tangent frame.
    ///
    /// Their source, normal offset, parameter, frame, and translation cancel
    /// structurally. Only the signed tangent-distance difference and one
    /// source-tangent polynomial remain, so a mixed represented/recursive
    /// chord relation never needs four Cartesian endpoint enclosures.
    pub(in crate::bezier_offset) fn shared_tangent_displacement_linear_form_sign(
        &self,
        other: &Self,
        coefficient_x: &Real,
        coefficient_y: &Real,
        policy: &CurveContext,
    ) -> Option<CurveResult<Classification<RealSign>>> {
        let displacement_sign = match self.shared_tangent_displacement_sign(other, policy)? {
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => {
                return Some(Ok(Classification::Uncertain(reason)));
            }
        };
        let (tangent_x, tangent_y) = match self.frame_tangent_power_basis() {
            Ok(tangent) => tangent,
            Err(error) => return Some(Err(error)),
        };
        let polynomial = polynomial_add(
            &polynomial_scale(tangent_x, coefficient_x),
            &polynomial_scale(tangent_y, coefficient_y),
        );
        let sign = self.parameter_polynomial_sign(&polynomial, policy);
        Some(
            sign.map(|classification| {
                classification.map(|sign| product_sign(displacement_sign, sign))
            }),
        )
    }

    /// Sign the chord's cross or dot product with the displacement from
    /// this point to `other`. Both must use a common rational source
    /// and frame at one recursive parameter. Try the contact identity for
    /// a cross, then evaluate the hodograph against the support line.
    /// Missing field joins or a vanishing displacement can leave no proof.
    pub(in crate::bezier_offset) fn shared_rational_tangent_relation_sign_to_chord(
        &self,
        other: &Self,
        chord: &BezierAlgebraicChord2,
        cross: bool,
        policy: &CurveContext,
    ) -> Option<CurveResult<Classification<RealSign>>> {
        let shared_frame = self.data.parallel == other.data.parallel
            && self.data.parameter == other.data.parameter
            && self.data.frame_tangent == other.data.frame_tangent
            && self.data.translation_x == other.data.translation_x
            && self.data.translation_y == other.data.translation_y;
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
            let parameter = match &self.data.parameter {
                BezierAnalyticParallelPointParameter2::Bezier(_) => "bezier",
                BezierAnalyticParallelPointParameter2::SelectedFiber(_) => "selected",
                BezierAnalyticParallelPointParameter2::RecursiveProjective(_) => "recursive",
            };
            let source = match self.data.parallel.source() {
                BezierParallelSource2::Quadratic(_) => "quadratic",
                BezierParallelSource2::Cubic(_) => "cubic",
                BezierParallelSource2::Rational(_) => "rational",
            };
            eprintln!(
                "retained rational tangent candidate shared={shared_frame} parameter={parameter} source={source}"
            );
        }
        if !shared_frame {
            return None;
        }
        let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
        else {
            return None;
        };
        let BezierParallelSource2::Rational(source) = self.data.parallel.source() else {
            return None;
        };
        for point in [self, other] {
            if let Classification::Uncertain(reason) = point.consume_policy(policy) {
                return Some(Ok(Classification::Uncertain(reason)));
            }
        }
        let displacement = &other.data.tangent_distance - &self.data.tangent_distance;
        let source_direction = match real_sign(&displacement, &CurveContext::STRICT) {
            Some(sign @ (RealSign::Negative | RealSign::Positive)) => sign,
            Some(RealSign::Zero) | None => return None,
        };
        let result = cross
            .then(|| {
                parameter.chord_rational_tangent_cross_sign(chord, source, source_direction, policy)
            })
            .flatten();
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
            eprintln!("retained rational tangent identity result={result:?}");
        }
        if result.is_some() {
            return result;
        }

        let support = chord.retained_support();
        let line = match support.recursive_projective_support_line(policy) {
            Ok(Some(line)) => line,
            Ok(None) => return None,
            Err(error) => return Some(Err(error)),
        };
        let (tangent_x, tangent_y) = match self.frame_tangent_power_basis() {
            Ok(tangent) => tangent,
            Err(error) => return Some(Err(error)),
        };
        let reversed = chord.retained_support_orientation_is_reversed();
        let orient = |sign| {
            let sign = product_sign(sign, source_direction);
            if reversed {
                product_sign(sign, RealSign::Negative)
            } else {
                sign
            }
        };

        // Exact and compact-witness line coefficients can be absorbed into
        // the ordinary hodograph polynomial immediately.  This covers exact
        // axes and other source-free supports without manufacturing a
        // foreign empty recursive base merely to join it to the contact.
        if let (Some(line_x), Some(line_y)) = (
            line.x.exact_real_value_with_retained_witnesses(),
            line.y.exact_real_value_with_retained_witnesses(),
        ) {
            let polynomial = if cross {
                polynomial_add(
                    &polynomial_scale(tangent_x, &line_x),
                    &polynomial_scale(tangent_y, &line_y),
                )
            } else {
                polynomial_subtract(
                    &polynomial_scale(tangent_x, &line_y),
                    &polynomial_scale(tangent_y, &line_x),
                )
            };
            let sign = match parameter.polynomial_sign(&polynomial, policy) {
                Ok(classification) => classification.map(orient),
                Err(error) => return Some(Err(error)),
            };
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
                eprintln!("retained exact-line tangent result={sign:?}");
            }
            return Some(Ok(sign));
        }

        // A projective contact already owns its selected scalar in the
        // recursive field.  Evaluate only the homogeneous hodograph there;
        // the tangent-line constant and its positive speed radical cannot
        // affect a direction cross product and would add a needless tower
        // generator before the field join.
        if parameter.projective_scalar().is_some() {
            let tangent_degree = tangent_x.len().max(tangent_y.len()).saturating_sub(1);
            let [x, y] = [tangent_x, tangent_y]
                .map(|axis| parameter.homogeneous_polynomial_value(axis, tangent_degree));
            let tangent = match optional_recursive_image((|| {
                let x = x?;
                let y = y?;
                let denominator = x.field().constant(Real::one())?;
                Ok(BezierRecursiveQuadraticProjectivePoint2 { x, y, denominator })
            })()) {
                Classification::Decided(point) => point?,
                Classification::Uncertain(reason) => {
                    return Some(Ok(Classification::Uncertain(reason)));
                }
            };

            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
                let tangent_field = tangent.denominator.field();
                let tangent_depth = tangent_field.extension_depth();
                let tangent_base = tangent_field.retained_base();
                let line_field = line.denominator.field();
                let line_depth = line_field.extension_depth();
                let line_base = line_field.retained_base();
                eprintln!(
                    "retained projective tangent fields=({}+{},{}+{}) shared-base={} line-lifts={} tangent-lifts={}",
                    tangent_base.sources().len(),
                    tangent_depth,
                    line_base.sources().len(),
                    line_depth,
                    triomphe::Arc::ptr_eq(tangent_base, line_base),
                    line.lifted_to(&tangent.denominator.field()).is_ok(),
                    tangent.lifted_to(&line.denominator.field()).is_ok(),
                );
            }
            let (_, line, tangent) = match line.joined_pair(&tangent, policy) {
                Ok(Classification::Decided(Some(joined))) => joined,
                Ok(Classification::Decided(None)) => return None,
                Ok(Classification::Uncertain(reason)) => {
                    return Some(Ok(Classification::Uncertain(reason)));
                }
                Err(error) => return Some(Err(error)),
            };
            let value = if cross {
                line.x
                    .multiply(&tangent.x)
                    .and_then(|x| line.y.multiply(&tangent.y).and_then(|y| x.add(&y)))
            } else {
                line.y
                    .multiply(&tangent.x)
                    .and_then(|x| line.x.multiply(&tangent.y).and_then(|y| x.subtract(&y)))
            };
            let value = match optional_recursive_image(value) {
                Classification::Decided(value) => value?,
                Classification::Uncertain(reason) => {
                    return Some(Ok(Classification::Uncertain(reason)));
                }
            };
            let sign = match value.sign(policy) {
                Ok(classification) => classification.map(orient),
                Err(error) => return Some(Err(error)),
            };
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
                let depth = value.field().extension_depth();
                eprintln!(
                    "retained projective tangent result={sign:?} depth={}",
                    depth,
                );
            }
            return Some(Ok(sign));
        }

        // A local polynomial contact need not have been selected against the
        // chord currently querying its tangent.  Its hodograph still lives at
        // the same retained scalar, however, so `cross(chord, tangent)` is one
        // polynomial in that scalar with the chord-line coefficients in the
        // recursive coefficient field.  Replay that polynomial through the
        // selected root authority instead of promoting the contact to an
        // independent dense source axis.
        #[cfg(test)]
        let authority = parameter.polynomial_authority()?;
        let degree = tangent_x.len().max(tangent_y.len());
        let zero = Real::zero();
        let coefficients = crate::storage::collect_proof((0..degree).map(|index| {
            if cross {
                line.x
                    .scale(tangent_x.get(index).unwrap_or(&zero))?
                    .add(&line.y.scale(tangent_y.get(index).unwrap_or(&zero))?)
            } else {
                line.y
                    .scale(tangent_x.get(index).unwrap_or(&zero))?
                    .subtract(&line.x.scale(tangent_y.get(index).unwrap_or(&zero))?)
            }
        }));
        let coefficients = match optional_recursive_image(coefficients) {
            Classification::Decided(value) => value?,
            Classification::Uncertain(reason) => {
                return Some(Ok(Classification::Uncertain(reason)));
            }
        };
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
            let authority_depth = authority.field.extension_depth();
            let authority_base = authority.field.retained_base();
            let line_field = line.denominator.field();
            let line_depth = line_field.extension_depth();
            let line_base = line_field.retained_base();
            eprintln!(
                "retained polynomial tangent fields=({}+{},{}+{}) shared-base={} query-lifts={} authority-lifts={}",
                authority_base.sources().len(),
                authority_depth,
                line_base.sources().len(),
                line_depth,
                triomphe::Arc::ptr_eq(authority_base, line_base),
                coefficients
                    .iter()
                    .all(|coefficient| authority.field.lift(coefficient).is_ok()),
                authority.coefficients.iter().all(|coefficient| line
                    .denominator
                    .field()
                    .lift(coefficient)
                    .is_ok()),
            );
        }
        let mut sign = match parameter.recursive_polynomial_sign_joined(&coefficients, policy) {
            Ok(classification) => classification,
            Err(error) => return Some(Err(error)),
        };
        sign = sign.map(orient);
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
            eprintln!("retained polynomial tangent result={sign:?}");
        }
        Some(Ok(sign))
    }

    /// Replaces this zero-distance finite-chord contact by the opposite
    /// authored endpoint when `shared_endpoint` is the other authored
    /// endpoint. The replacement preserves the contact-to-shared ray up to a
    /// strictly positive scale certified by the stored finite location.
    pub(in crate::bezier_offset) fn recursive_chord_collinear_support_endpoint<'a>(
        &'a self,
        shared_endpoint: &CurvePoint2,
        policy: &CurveContext,
    ) -> Option<&'a CurvePoint2> {
        if self.data.parallel.distance().zero_status() != ZeroKnowledge::Zero
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_x.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_y.zero_status() != ZeroKnowledge::Zero
            || !self.consume_policy(policy).is_decided()
        {
            return None;
        }
        let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
        else {
            return None;
        };
        parameter.validate_policy(policy).ok()?;
        let BezierRecursiveProjectiveParameterIdentity2::ChordRationalTangent(identity) =
            parameter.data.identity.as_deref()?
        else {
            return None;
        };
        let BezierParallelSource2::Rational(source) = self.data.parallel.source() else {
            return None;
        };
        if source != &identity.source {
            return None;
        }
        let shared_location = if shared_endpoint.shares_storage(identity.chord.start())
            || shared_endpoint == identity.chord.start()
        {
            BezierRecursiveChordContactLocation2::Start
        } else if shared_endpoint.shares_storage(identity.chord.end())
            || shared_endpoint == identity.chord.end()
        {
            BezierRecursiveChordContactLocation2::End
        } else {
            return None;
        };
        if shared_location == identity.chord_location {
            return None;
        }
        Some(match shared_location {
            BezierRecursiveChordContactLocation2::Start => identity.chord.end(),
            BezierRecursiveChordContactLocation2::End => identity.chord.start(),
            BezierRecursiveChordContactLocation2::Interior => unreachable!(),
        })
    }

    /// Classifies the shared endpoint against the diagonal from this
    /// Boolean-published rational contact to `other_endpoint`.
    ///
    /// The recursive identity certifies that the contact lies on its authored
    /// finite chord. When the shared endpoint is one authored chord endpoint,
    /// replacing the contact by the opposite authored endpoint multiplies the
    /// oriented area by a strictly positive factor. If that opposite endpoint
    /// and `other_endpoint` are selected-radial images, their fields then
    /// cancel through the native radial predicate instead of being rebuilt in
    /// Cartesian form.
    pub(in crate::bezier_offset) fn recursive_chord_contact_to_endpoint_oriented_side(
        &self,
        other_endpoint: &CurvePoint2,
        shared_endpoint: &CurvePoint2,
        policy: &CurveContext,
    ) -> Option<CurveResult<Classification<crate::classify::LineSide>>> {
        let authored_endpoint =
            self.recursive_chord_collinear_support_endpoint(shared_endpoint, policy)?;
        Some((|| {
            let reverse_side = |side| match side {
                crate::classify::LineSide::Left => crate::classify::LineSide::Right,
                crate::classify::LineSide::On => crate::classify::LineSide::On,
                crate::classify::LineSide::Right => crate::classify::LineSide::Left,
            };
            let side = match (authored_endpoint, other_endpoint, shared_endpoint) {
                (
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(authored)),
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(other)),
                    shared,
                ) => {
                    authored.common_untranslated_radial_line_oriented_side(other, shared, policy)?
                }
                (
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(authored)),
                    other,
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(shared)),
                ) => authored
                    .common_untranslated_radial_line_oriented_side(shared, other, policy)?
                    .map(reverse_side),
                _ => None,
            };
            let Some(side) = side else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-tangent-relation",
                "recursive-contact-to-radial-endpoint",
            );
            Ok(Classification::Decided(side))
        })())
    }

    /// Retain a Bézier source parameter on the specified parallel with no
    /// additional shift. The caller selects the branch and parameter.
    /// Coordinate evaluation checks the denominator and any required speed.
    pub(crate) fn new(
        parallel: BezierParallel2,
        parameter: BezierParameter2,
        policy: &CurveContext,
    ) -> Self {
        Self::new_with_tangent_distance_parameter(
            parallel,
            BezierAnalyticParallelPointParameter2::Bezier(parameter),
            Real::zero(),
            policy,
        )
    }

    /// Retain the selected root over its base parameter without computing
    /// a global eliminant. No tangent displacement or translation is added.
    pub(crate) fn new_selected_fiber(
        parallel: BezierParallel2,
        parameter: BezierAlgebraicSelectedFiberParameter2,
        policy: &CurveContext,
    ) -> Self {
        Self::new_with_tangent_distance_parameter(
            parallel,
            BezierAnalyticParallelPointParameter2::SelectedFiber(parameter),
            Real::zero(),
            policy,
        )
    }

    /// Authors a point, optionally displaced along the unit tangent, without
    /// promoting the retained source parameter into a global algebraic root.
    /// This is the shared construction boundary for Boolean-published
    /// selected and recursive fragments that later re-enter offset/corner
    /// operations.
    pub(crate) fn new_with_region_parameter_and_tangent_distance(
        parallel: BezierParallel2,
        parameter: &CurveParameter2,
        tangent_distance: Real,
        policy: &CurveContext,
    ) -> Option<Self> {
        Self::new_with_region_parameter_and_frame_tangent(
            parallel,
            parameter,
            None,
            tangent_distance,
            policy,
        )
    }

    /// Attach an optional oriented frame for a one-sided source limit.
    /// Keep the native Bézier, selected-fiber or recursive chart. Other
    /// region parameters have no representation here. The caller certifies
    /// the frame on the selected branch and the sign of the displacement.
    pub(in crate::bezier_offset) fn new_with_region_parameter_and_frame_tangent(
        parallel: BezierParallel2,
        parameter: &CurveParameter2,
        frame_tangent: Option<Arc<BezierAnalyticParallelTangentField2>>,
        tangent_distance: Real,
        policy: &CurveContext,
    ) -> Option<Self> {
        let parameter = if let Some(parameter) = parameter.as_bezier_parameter() {
            BezierAnalyticParallelPointParameter2::Bezier(parameter.clone())
        } else if let Some(parameter) = parameter.as_selected_fiber() {
            BezierAnalyticParallelPointParameter2::SelectedFiber(parameter.clone())
        } else {
            BezierAnalyticParallelPointParameter2::RecursiveProjective(
                parameter.as_recursive_projective()?.clone(),
            )
        };
        Some(Self {
            data: Arc::new(BezierAnalyticParallelPointData2 {
                parallel,
                parameter,
                frame_tangent,
                tangent_distance,
                translation_x: Real::zero(),
                translation_y: Real::zero(),
                policy: policy.retained_object_policy(),
                bounds_cache: Mutex::new(None),
                recursive_projective_point: OnceLock::new(),
            }),
        })
    }

    /// Maps a zero-distance rational-source point onto one coordinate of a
    /// collinear rational target without first resolving its point image.
    /// Constant source coordinates therefore remain O(target degree), even
    /// when the contact parameter's eliminant has high degree.
    pub(in crate::bezier_offset) fn zero_distance_rational_source_parameters_for_axis(
        &self,
        target: &RationalBezier2,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<Vec<BezierParameter2>>>> {
        if !policy.accepts_retained_policy(self.data.policy)
            || self.data.parallel.distance().zero_status() != ZeroKnowledge::Zero
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_x.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_y.zero_status() != ZeroKnowledge::Zero
        {
            return Ok(None);
        }
        let BezierParallelSource2::Rational(source) = self.data.parallel.source() else {
            return Ok(None);
        };
        let BezierAnalyticParallelPointParameter2::Bezier(parameter) = &self.data.parameter else {
            return Ok(None);
        };
        if let Classification::Uncertain(reason) = self.consume_policy(policy) {
            return Ok(Some(Classification::Uncertain(reason)));
        }
        let point = source.homogeneous_power_basis()?;
        let target = target.homogeneous_power_basis()?;
        let point_axis = match axis {
            Axis2::X => &point.x_numerator,
            Axis2::Y => &point.y_numerator,
        };
        let target_axis = match axis {
            Axis2::X => &target.x_numerator,
            Axis2::Y => &target.y_numerator,
        };
        let equation = bivariate_subtract(
            &bivariate_outer_product(&point.weight, target_axis)?,
            &bivariate_outer_product(point_axis, &target.weight)?,
        );
        if equation
            .coefficients
            .iter()
            .skip(1)
            .flatten()
            .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
        {
            let coefficients = equation
                .coefficients
                .first()
                .expect("a bivariate point-coordinate equation retains one row");
            let polynomial = match polynomial_from_coefficients(coefficients.clone(), policy)? {
                Classification::Decided(Some(polynomial)) => polynomial,
                Classification::Decided(None) => {
                    return Ok(Some(Classification::Uncertain(UncertaintyReason::Boundary)));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            };
            return Ok(Some(
                polynomial.isolate_unit_interval_roots_with_policy(policy)?,
            ));
        }
        let projection = selected_parameter_fiber_parameters(
            &equation,
            parameter,
            MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
            MAX_SELECTED_FIBER_QUOTIENT_DEGREE,
            &CurveParameterRange2::unit(),
            policy,
        )?;
        Ok(Some(match projection {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(parameters)) => {
                Classification::Decided(parameters)
            }
            Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate,
            ) => Classification::Uncertain(UncertaintyReason::Boundary),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        }))
    }

    /// Retains one exact point in the source curve's selected orthonormal
    /// frame. `parallel.distance()` is the signed unit-normal displacement and
    /// `tangent_distance` is the signed unit-tangent displacement.
    pub(crate) fn new_with_tangent_distance(
        parallel: BezierParallel2,
        parameter: BezierParameter2,
        tangent_distance: Real,
        policy: &CurveContext,
    ) -> Self {
        Self::new_with_tangent_distance_parameter(
            parallel,
            BezierAnalyticParallelPointParameter2::Bezier(parameter),
            tangent_distance,
            policy,
        )
    }

    /// Start with the source differential and no world translation.
    /// The supplied distance multiplies the unit tangent. Both caches
    /// start empty and clones subsequently share their successful proofs.
    pub(in crate::bezier_offset) fn new_with_tangent_distance_parameter(
        parallel: BezierParallel2,
        parameter: BezierAnalyticParallelPointParameter2,
        tangent_distance: Real,
        policy: &CurveContext,
    ) -> Self {
        Self {
            data: Arc::new(BezierAnalyticParallelPointData2 {
                parallel,
                parameter,
                frame_tangent: None,
                tangent_distance,
                translation_x: Real::zero(),
                translation_y: Real::zero(),
                policy: policy.retained_object_policy(),
                bounds_cache: Mutex::new(None),
                recursive_projective_point: OnceLock::new(),
            }),
        }
    }

    /// Borrow the reduced tangent at a selected branch limit, otherwise
    /// request the source differential and propagate any construction error.
    /// The components have increasing powers and are not normalized.
    pub(in crate::bezier_offset) fn frame_tangent_power_basis(
        &self,
    ) -> CurveResult<(&[Real], &[Real])> {
        if let Some(tangent) = &self.data.frame_tangent {
            return Ok((&tangent.x, &tangent.y));
        }
        let differential = self.data.parallel.differential()?;
        Ok((&differential.tangent_x, &differential.tangent_y))
    }

    /// A constant regular frame is a represented translation, even when its
    /// speed is irrational. Reuse those coefficients in the parameter's field
    /// instead of adjoining another copy of the same positive speed root.
    pub(in crate::bezier_offset) fn constant_frame_translation(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<[Real; 2]>> {
        let mut translation = [
            self.data.translation_x.clone(),
            self.data.translation_y.clone(),
        ];
        if self.data.parallel.distance().zero_status() == ZeroKnowledge::Zero
            && self.data.tangent_distance.zero_status() == ZeroKnowledge::Zero
        {
            return Ok(Some(translation));
        }
        let (x, y) = self.frame_tangent_power_basis()?;
        if [x, y].into_iter().any(|component| {
            component
                .iter()
                .skip(1)
                .any(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
        }) {
            return Ok(None);
        }
        let x = x.first().cloned().unwrap_or_else(Real::zero);
        let y = y.first().cloned().unwrap_or_else(Real::zero);
        let speed_squared = &x * &x + &y * &y;
        if real_sign(&speed_squared, &policy.strict_counterpart()) != Some(RealSign::Positive) {
            return Ok(None);
        }
        let speed = speed_squared.sqrt()?;
        let normal = self.data.parallel.distance();
        let tangent = &self.data.tangent_distance;
        translation[0] =
            &translation[0] + (Real::diff_of_products(tangent, &x, normal, &y) / &speed)?;
        translation[1] = &translation[1] + ((tangent * &y + normal * &x) / speed)?;
        Ok(Some(translation))
    }

    /// Publishes the authored tangent support shared with `end` directly in
    /// the selected parameter field.
    ///
    /// Reconstructing both displaced endpoints and subtracting them repeats
    /// the same selected root and positive speed radical.  For source point
    /// `Q=(X/W,Y/W)`, tangent `H=(Hx,Hy)`, and normal distance `d`, the
    /// positively oriented tangent line has homogeneous coefficients
    ///
    /// `(-Hy*W, Hx*W, Hy*X - Hx*Y - d*W*sqrt(Hx^2+Hy^2))`.
    ///
    /// Tangential displacement cancels identically.  Retaining this compact
    /// line avoids adjoining two independently rebuilt copies of the same
    /// speed root when a miter point is classified against a third support.
    /// An interrupted root lookup or construction leaves the line undecided.
    pub(in crate::bezier_offset) fn recursive_tangent_line_to(
        &self,
        end: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveQuadraticProjectivePoint2>>> {
        if !policy.accepts_retained_policy(self.data.policy)
            || !policy.accepts_retained_policy(end.data.policy)
            || self.data.parallel != end.data.parallel
            || self.data.parameter != end.data.parameter
            || self.data.frame_tangent != end.data.frame_tangent
            || self.data.translation_x != end.data.translation_x
            || self.data.translation_y != end.data.translation_y
        {
            return Ok(Classification::Decided(None));
        }
        decided!(self.consume_policy(policy), Ok);
        decided!(end.consume_policy(policy), Ok);
        let displacement = &end.data.tangent_distance - &self.data.tangent_distance;
        let displacement_sign = match real_sign(&displacement, &CurveContext::STRICT) {
            Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Some(RealSign::Zero) => {
                return Err(CurveError::Topology(
                    "an authored analytic tangent support retained zero displacement".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let source_weight_sign = match self.data.parallel.source() {
            BezierParallelSource2::Quadratic(_) | BezierParallelSource2::Cubic(_) => {
                RealSign::Positive
            }
            BezierParallelSource2::Rational(source) => {
                match self.parameter_polynomial_sign(
                    &source.homogeneous_power_basis()?.weight,
                    &policy.strict_counterpart(),
                )? {
                    Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => {
                        sign
                    }
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "an analytic tangent support retained a zero source denominator".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        };
        let orientation = Real::from(match product_sign(displacement_sign, source_weight_sign) {
            RealSign::Positive => 1_i8,
            RealSign::Negative => -1_i8,
            RealSign::Zero => unreachable!("both analytic tangent orientation factors are nonzero"),
        });
        let source = self.data.parallel.source_power_basis()?;
        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let translated_x = polynomial_add(
            source.x_numerator,
            &polynomial_scale(weight, &self.data.translation_x),
        );
        let translated_y = polynomial_add(
            source.y_numerator,
            &polynomial_scale(weight, &self.data.translation_y),
        );
        let (tangent_x, tangent_y) = self.frame_tangent_power_basis()?;
        let speed_squared = polynomial_add(
            &polynomial_multiply(tangent_x, tangent_x),
            &polynomial_multiply(tangent_y, tangent_y),
        );
        let line_a = polynomial_scale(&polynomial_multiply(tangent_y, weight), &Real::from(-1_i8));
        let line_b = polynomial_multiply(tangent_x, weight);
        let line_c = polynomial_subtract(
            &polynomial_multiply(tangent_y, &translated_x),
            &polynomial_multiply(tangent_x, &translated_y),
        );

        if let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
            && parameter.projective_scalar().is_some()
        {
            parameter.validate_policy(policy)?;
            let source_degree = [translated_x.len(), translated_y.len(), weight.len()]
                .into_iter()
                .max()
                .unwrap_or(1)
                .saturating_sub(1);
            let tangent_degree = tangent_x.len().max(tangent_y.len()).saturating_sub(1);
            let Some(line_degree) = source_degree.checked_add(tangent_degree) else {
                return Ok(Classification::Decided(None));
            };
            let Some(speed_degree) = tangent_degree.checked_mul(2) else {
                return Ok(Classification::Decided(None));
            };
            let (Some(line_a), Some(line_b), Some(line_c), Some(weight), Some(speed_squared)) = (
                decided!(
                    optional_recursive_image(
                        parameter.homogeneous_polynomial_value(&line_a, line_degree)
                    ),
                    Ok
                ),
                decided!(
                    optional_recursive_image(
                        parameter.homogeneous_polynomial_value(&line_b, line_degree)
                    ),
                    Ok
                ),
                decided!(
                    optional_recursive_image(
                        parameter.homogeneous_polynomial_value(&line_c, line_degree)
                    ),
                    Ok
                ),
                decided!(
                    optional_recursive_image(
                        parameter.homogeneous_polynomial_value(weight, source_degree)
                    ),
                    Ok
                ),
                decided!(
                    optional_recursive_image(
                        parameter.homogeneous_polynomial_value(&speed_squared, speed_degree)
                    ),
                    Ok
                ),
            ) else {
                return Ok(Classification::Decided(None));
            };
            let mut field = speed_squared.field();
            let speed = if let Some(speed) =
                decided!(field.retained_positive_square_root(&speed_squared), Ok)
            {
                speed
            } else {
                match policy.strict_predicate_pass(|| {
                    parameter.polynomial_sign(
                        &polynomial_add(
                            &polynomial_multiply(tangent_x, tangent_x),
                            &polynomial_multiply(tangent_y, tangent_y),
                        ),
                        policy,
                    )
                })? {
                    Classification::Decided(RealSign::Positive) => {}
                    Classification::Decided(RealSign::Zero) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Decided(RealSign::Negative) => {
                        return Err(CurveError::Topology(
                            "an analytic tangent support retained negative squared speed".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                let Some(extension) =
                    decided!(optional_recursive_image(field.extension(speed_squared)), Ok)
                else {
                    return Ok(Classification::Decided(None));
                };
                let Some(speed) = decided!(extension.extension_generator(), Ok) else {
                    return Ok(Classification::Decided(None));
                };
                field = extension;
                speed
            };
            let (Some(line_a), Some(line_b), Some(line_c), Some(weight)) = (
                decided!(optional_recursive_image(field.lift(&line_a)), Ok),
                decided!(optional_recursive_image(field.lift(&line_b)), Ok),
                decided!(optional_recursive_image(field.lift(&line_c)), Ok),
                decided!(optional_recursive_image(field.lift(&weight)), Ok),
            ) else {
                return Ok(Classification::Decided(None));
            };
            let Some(line_c) = decided!(
                optional_recursive_image(
                    weight
                        .multiply(&speed)
                        .and_then(|normal| normal.scale(self.data.parallel.distance()))
                        .and_then(|normal| line_c.subtract(&normal))
                ),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            return Ok(Classification::Decided(Some(
                BezierRecursiveQuadraticProjectivePoint2 {
                    x: decided!(Classification::from(line_a.scale(&orientation)), Ok),
                    y: decided!(Classification::from(line_b.scale(&orientation)), Ok),
                    denominator: decided!(Classification::from(line_c.scale(&orientation)), Ok),
                },
            )));
        }

        let parameter = match &self.data.parameter {
            BezierAnalyticParallelPointParameter2::Bezier(parameter) => parameter.clone(),
            BezierAnalyticParallelPointParameter2::SelectedFiber(parameter) => {
                decided!(
                    selected_fiber::strict_fiber_comparison(Some(parameter), None, policy, || {
                        parameter.promoted_bezier_parameter_complete(policy)
                    })?,
                    Ok
                )
            }
            BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) => {
                decided!(
                    policy.strict_predicate_pass(|| {
                        parameter.promoted_bezier_parameter_complete(policy)
                    })?,
                    Ok
                )
            }
        };
        match policy.strict_predicate_pass(|| {
            signed_coefficients_at_parameter(&speed_squared, &parameter, policy)
        })? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "an analytic tangent support retained negative squared speed".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let source_root = bezier_parameter_root_representation(&parameter)?;
        let tensor =
            |coefficients: &[Real]| DenseTensorPolynomial::from_axis_polynomial(1, 0, coefficients);
        let Some(speed_squared) = tensor(&speed_squared) else {
            return Ok(Classification::Decided(None));
        };
        let one = decided!(recursive_unit_tensor(1), Ok);
        let Some(field) = decided!(
            RecursiveQuadraticField::base(
                decided!(crate::storage::singleton(source_root), Ok),
                speed_squared,
                one
            ),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let RecursiveQuadraticField::Base(base) = &field else {
            unreachable!("an analytic tangent line begins at its dense base")
        };
        let rational = |coefficients: &[Real]| {
            recursive_quadratic_rational_value(
                base,
                tensor(coefficients).ok_or(UncertaintyReason::StorageUnavailable)?,
            )
        };
        let line_with_speed = |rational_coefficients: &[Real], speed_coefficients: &[Real]| {
            let zero = DenseTensorPolynomial::zero(vec![1])
                .ok_or(UncertaintyReason::StorageUnavailable)?;
            RecursiveQuadraticValue::from_base(
                base.clone(),
                TwoSquareRootExpression {
                    rational: tensor(rational_coefficients)
                        .ok_or(UncertaintyReason::StorageUnavailable)?,
                    first: tensor(speed_coefficients)
                        .ok_or(UncertaintyReason::StorageUnavailable)?,
                    second: zero.clone(),
                    product: zero,
                },
            )
        };
        let normal = polynomial_scale(weight, &(-self.data.parallel.distance().clone()));
        let (Some(line_a), Some(line_b), Some(line_c)) = (
            decided!(optional_recursive_image(rational(&line_a)), Ok),
            decided!(optional_recursive_image(rational(&line_b)), Ok),
            decided!(
                optional_recursive_image(line_with_speed(&line_c, &normal)),
                Ok
            ),
        ) else {
            return Ok(Classification::Decided(None));
        };
        Ok(Classification::Decided(Some(
            BezierRecursiveQuadraticProjectivePoint2 {
                x: decided!(Classification::from(line_a.scale(&orientation)), Ok),
                y: decided!(Classification::from(line_b.scale(&orientation)), Ok),
                denominator: decided!(Classification::from(line_c.scale(&orientation)), Ok),
            },
        )))
    }

    /// Evaluates this point directly in an endpoint's existing recursive
    /// projective field. Source coordinates share one homogeneous degree; the
    /// tangent frame shares another. Adjoining the strictly positive source
    /// speed therefore preserves every scale factor and the authored radical
    /// sheet without first projecting the endpoint onto a global polynomial.
    pub(in crate::bezier_offset) fn recursive_projective_point_from_recursive_parameter(
        &self,
        parameter: &BezierRecursiveProjectiveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveQuadraticProjectivePoint2>>> {
        parameter.validate_policy(policy)?;
        let source_weight_sign = match self.data.parallel.source() {
            BezierParallelSource2::Quadratic(_) | BezierParallelSource2::Cubic(_) => {
                Some(RealSign::Positive)
            }
            BezierParallelSource2::Rational(source) => {
                match parameter.polynomial_sign(
                    &source.homogeneous_power_basis()?.weight,
                    &policy.strict_counterpart(),
                )? {
                    Classification::Decided(sign) => Some(sign),
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(_) => None,
                }
            }
        };
        let source = self.data.parallel.source_power_basis()?;
        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let translation = self.constant_frame_translation(policy)?;
        let (translation_x, translation_y) = translation.as_ref().map_or(
            (&self.data.translation_x, &self.data.translation_y),
            |[x, y]| (x, y),
        );
        let translated_x =
            polynomial_add(source.x_numerator, &polynomial_scale(weight, translation_x));
        let translated_y =
            polynomial_add(source.y_numerator, &polynomial_scale(weight, translation_y));
        let source_degree = [translated_x.len(), translated_y.len(), weight.len()]
            .into_iter()
            .max()
            .unwrap_or(1)
            .saturating_sub(1);
        let Some(translated_x) = decided!(
            optional_recursive_image(
                parameter.homogeneous_polynomial_value(&translated_x, source_degree)
            ),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let Some(translated_y) = decided!(
            optional_recursive_image(
                parameter.homogeneous_polynomial_value(&translated_y, source_degree)
            ),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let Some(weight_value) = decided!(
            optional_recursive_image(parameter.homogeneous_polynomial_value(weight, source_degree)),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let point = if translation.is_some() {
            BezierRecursiveQuadraticProjectivePoint2 {
                x: translated_x,
                y: translated_y,
                denominator: weight_value,
            }
        } else {
            let (tangent_x, tangent_y) = self.frame_tangent_power_basis()?;
            let mut unresolved_component = None;
            let mut certified_nonzero_component = false;
            for component in [tangent_x, tangent_y] {
                if component
                    .iter()
                    .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
                {
                    continue;
                }
                match policy
                    .strict_predicate_pass(|| parameter.polynomial_sign(component, policy))?
                {
                    Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                        certified_nonzero_component = true;
                        break;
                    }
                    Classification::Decided(RealSign::Zero) => {}
                    Classification::Uncertain(reason) => {
                        if reason.is_resource_failure() {
                            return Ok(Classification::Uncertain(reason));
                        }
                        unresolved_component.get_or_insert(reason);
                    }
                }
            }
            if !certified_nonzero_component {
                return Ok(Classification::Uncertain(
                    unresolved_component.unwrap_or(UncertaintyReason::Boundary),
                ));
            }
            let tangent_degree = tangent_x.len().max(tangent_y.len()).saturating_sub(1);
            let Some(speed_degree) = tangent_degree.checked_mul(2) else {
                return Ok(Classification::Decided(None));
            };
            let Some(frame_degree) = source_degree.checked_add(tangent_degree) else {
                return Ok(Classification::Decided(None));
            };
            let frame_x = polynomial_subtract(
                &polynomial_scale(tangent_x, &self.data.tangent_distance),
                &polynomial_scale(tangent_y, self.data.parallel.distance()),
            );
            let frame_y = polynomial_add(
                &polynomial_scale(tangent_x, self.data.parallel.distance()),
                &polynomial_scale(tangent_y, &self.data.tangent_distance),
            );
            let speed_squared = polynomial_add(
                &polynomial_multiply(tangent_x, tangent_x),
                &polynomial_multiply(tangent_y, tangent_y),
            );
            let Some(speed_squared) = decided!(
                optional_recursive_image(
                    parameter.homogeneous_polynomial_value(&speed_squared, speed_degree)
                ),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let Some(frame_x) = decided!(
                optional_recursive_image(parameter.homogeneous_polynomial_value(
                    &polynomial_multiply(weight, &frame_x),
                    frame_degree
                )),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let Some(frame_y) = decided!(
                optional_recursive_image(parameter.homogeneous_polynomial_value(
                    &polynomial_multiply(weight, &frame_y),
                    frame_degree
                )),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let field = speed_squared.field();
            let Some(extension) =
                decided!(optional_recursive_image(field.extension(speed_squared)), Ok)
            else {
                return Ok(Classification::Decided(None));
            };
            let Some(speed) = decided!(
                optional_recursive_image(extension.element(
                    decided!(Classification::from(field.constant(Real::zero())), Ok),
                    decided!(Classification::from(field.constant(Real::one())), Ok),
                )),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let Some(translated_x) =
                decided!(optional_recursive_image(extension.lift(&translated_x)), Ok)
            else {
                return Ok(Classification::Decided(None));
            };
            let Some(translated_y) =
                decided!(optional_recursive_image(extension.lift(&translated_y)), Ok)
            else {
                return Ok(Classification::Decided(None));
            };
            let Some(weight_value) =
                decided!(optional_recursive_image(extension.lift(&weight_value)), Ok)
            else {
                return Ok(Classification::Decided(None));
            };
            let Some(frame_x) = decided!(optional_recursive_image(extension.lift(&frame_x)), Ok)
            else {
                return Ok(Classification::Decided(None));
            };
            let Some(frame_y) = decided!(optional_recursive_image(extension.lift(&frame_y)), Ok)
            else {
                return Ok(Classification::Decided(None));
            };
            let Some(point) = decided!(
                optional_recursive_image((|| {
                    Ok(BezierRecursiveQuadraticProjectivePoint2 {
                        x: translated_x.multiply(&speed)?.add(&frame_x)?,
                        y: translated_y.multiply(&speed)?.add(&frame_y)?,
                        denominator: weight_value.multiply(&speed)?,
                    })
                })()),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            point
        };
        let point = match source_weight_sign {
            // The recursive parameter denominator is strictly positive, as
            // is every adjoined speed. The source denominator sign at the
            // retained parameter certifies the projective denominator and
            // avoids expanding its deep recursive norm merely to normalize a
            // point that was authored on that sheet.
            Some(RealSign::Positive) => point,
            Some(RealSign::Negative) => {
                let negative = Real::from(-1_i8);
                BezierRecursiveQuadraticProjectivePoint2 {
                    x: decided!(Classification::from(point.x.scale(&negative)), Ok),
                    y: decided!(Classification::from(point.y.scale(&negative)), Ok),
                    denominator: decided!(
                        Classification::from(point.denominator.scale(&negative)),
                        Ok
                    ),
                }
            }
            Some(RealSign::Zero) => {
                return Err(CurveError::Topology(
                    "a recursive analytic point retained a zero source denominator".into(),
                ));
            }
            None => decided!(positive_recursive_projective_point(point)?, Ok),
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-projective-point",
            "analytic-parallel-retained-parameter",
        );
        Ok(Classification::Decided(Some(point)))
    }

    /// Imports this retained analytic point into one recursive projective
    /// field without materializing its Cartesian coordinates independently.
    ///
    /// A selected-fiber parameter is promoted only at this cold carrier
    /// boundary, and its already-isolated root chooses the global parameter
    /// under a strict predicate pass. The source point and its positive speed
    /// square root then remain correlated in one dense base axis. Therefore
    /// APPROXIMATE_512 may still terminate later equality predicates, but can
    /// never select the construction field or radical sheet.
    pub(in crate::bezier_offset) fn recursive_projective_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveQuadraticProjectivePoint2>>> {
        policy.validate_retained_policy(self.data.policy)?;
        decided!(self.consume_policy(policy), Ok);
        if let Some(point) = self.data.recursive_projective_point.get() {
            return Ok(Classification::Decided(Some(point.clone())));
        }
        let selected = match &self.data.parameter {
            BezierAnalyticParallelPointParameter2::SelectedFiber(root) => Some(root),
            _ => None,
        };
        let result = selected_fiber::strict_fiber_comparison(selected, None, policy, || {
            self.compute_recursive_projective_point(policy)
        })?;
        if let Classification::Decided(Some(point)) = result {
            // Clones and concurrent queries must reuse the same selected
            // field, not merely reconstruct equivalent coefficient towers.
            // Only a strictly certified point is retained; uncertainty can
            // still be resolved by a later query with additional evidence.
            let _ = self.data.recursive_projective_point.set(point);
            return Ok(Classification::Decided(
                self.data.recursive_projective_point.get().cloned(),
            ));
        }
        Ok(result)
    }

    /// Build the cold projective witness under the caller's strict pass.
    /// Prefer a local parameter field. A bounded pass can reuse a projection
    /// but declines a new global promotion. Constant frames translate directly.
    /// A varying displaced frame needs positive speed. An unavailable field
    /// can leave the point without this optional representation.
    pub(in crate::bezier_offset) fn compute_recursive_projective_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveQuadraticProjectivePoint2>>> {
        let parameter = match &self.data.parameter {
            BezierAnalyticParallelPointParameter2::Bezier(parameter) => parameter.clone(),
            BezierAnalyticParallelPointParameter2::SelectedFiber(parameter) => {
                parameter.validate_policy(policy)?;
                // Keep the local field's correlations even when another query
                // has also cached a higher-degree native projection.
                if let Some(parameter) = parameter.recursive_projective_parameter(policy)?
                    && let Some(Some(point)) = decided!(
                        optional_coordinate_proof(
                            self.recursive_projective_point_from_recursive_parameter(
                                &parameter, policy
                            )
                        ),
                        Ok
                    )
                {
                    return Ok(Classification::Decided(Some(point)));
                }
                if let Some(parameter) = parameter.retained_bezier_parameter() {
                    parameter
                } else {
                    if policy.has_bounded_exact_predicate_budget() {
                        // New global projection is cold work. Reusing an
                        // existing native or local-field proof above is not.
                        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                    }
                    decided!(parameter.promoted_bezier_parameter_complete(policy)?, Ok)
                }
            }
            BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) => {
                parameter.validate_policy(policy)?;
                if parameter.projective_scalar().is_some() {
                    return self
                        .recursive_projective_point_from_recursive_parameter(parameter, policy);
                }
                if let Some(parameter) = parameter.data.projection.parameter.get() {
                    parameter.clone()
                } else {
                    if policy.has_bounded_exact_predicate_budget() {
                        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                    }
                    decided!(parameter.promoted_bezier_parameter_complete(policy)?, Ok)
                }
            }
        };
        let source = self.data.parallel.source_power_basis()?;
        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let translation = self.constant_frame_translation(policy)?;
        let (translation_x, translation_y) = translation.as_ref().map_or(
            (&self.data.translation_x, &self.data.translation_y),
            |[x, y]| (x, y),
        );
        let translated_x =
            polynomial_add(source.x_numerator, &polynomial_scale(weight, translation_x));
        let translated_y =
            polynomial_add(source.y_numerator, &polynomial_scale(weight, translation_y));
        let parameter_source = bezier_parameter_root_representation(&parameter)?;
        let tensor =
            |coefficients: &[Real]| DenseTensorPolynomial::from_axis_polynomial(1, 0, coefficients);
        let sources = decided!(crate::storage::singleton(parameter_source), Ok);
        let point = if translation.is_some() {
            let Some(field) = decided!(recursive_rational_base(sources), Ok) else {
                return Ok(Classification::Decided(None));
            };
            let RecursiveQuadraticField::Base(base) = &field else {
                unreachable!("an analytic point recursive field begins at its dense base")
            };
            let value = |coefficients: &[Real]| {
                recursive_quadratic_rational_value(
                    base,
                    tensor(coefficients).ok_or(UncertaintyReason::StorageUnavailable)?,
                )
            };
            let Some(point) = decided!(
                optional_recursive_image((|| {
                    Ok(BezierRecursiveQuadraticProjectivePoint2 {
                        x: value(&translated_x)?,
                        y: value(&translated_y)?,
                        denominator: value(weight)?,
                    })
                })()),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            point
        } else {
            let (frame_tangent_x, frame_tangent_y) = self.frame_tangent_power_basis()?;
            let speed_squared = polynomial_add(
                &polynomial_multiply(frame_tangent_x, frame_tangent_x),
                &polynomial_multiply(frame_tangent_y, frame_tangent_y),
            );
            match policy.strict_predicate_pass(|| {
                signed_coefficients_at_parameter(&speed_squared, &parameter, policy)
            })? {
                Classification::Decided(RealSign::Positive) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "an analytic point frame retained negative squared speed".into(),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let Some(speed_squared) = tensor(&speed_squared) else {
                return Ok(Classification::Decided(None));
            };
            let Some(field) = decided!(
                RecursiveQuadraticField::base(
                    sources,
                    speed_squared,
                    decided!(recursive_unit_tensor(1), Ok)
                ),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let RecursiveQuadraticField::Base(base) = &field else {
                unreachable!("an analytic point recursive field begins at its dense base")
            };
            let expression = |rational: &[Real], first: &[Real]| {
                let zero = DenseTensorPolynomial::zero(vec![1])
                    .ok_or(UncertaintyReason::StorageUnavailable)?;
                RecursiveQuadraticValue::from_base(
                    base.clone(),
                    TwoSquareRootExpression {
                        rational: tensor(rational).ok_or(UncertaintyReason::StorageUnavailable)?,
                        first: tensor(first).ok_or(UncertaintyReason::StorageUnavailable)?,
                        second: zero.clone(),
                        product: zero,
                    },
                )
            };
            let frame_x = polynomial_subtract(
                &polynomial_scale(frame_tangent_x, &self.data.tangent_distance),
                &polynomial_scale(frame_tangent_y, self.data.parallel.distance()),
            );
            let frame_y = polynomial_add(
                &polynomial_scale(frame_tangent_x, self.data.parallel.distance()),
                &polynomial_scale(frame_tangent_y, &self.data.tangent_distance),
            );
            let weighted_frame_x = polynomial_multiply(weight, &frame_x);
            let weighted_frame_y = polynomial_multiply(weight, &frame_y);
            let zero = [Real::zero()];
            let Some(point) = decided!(
                optional_recursive_image((|| {
                    Ok(BezierRecursiveQuadraticProjectivePoint2 {
                        x: expression(&weighted_frame_x, &translated_x)?,
                        y: expression(&weighted_frame_y, &translated_y)?,
                        denominator: expression(&zero, weight)?,
                    })
                })()),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            point
        };
        let point = decided!(positive_recursive_projective_point(point)?, Ok);
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-projective-point",
            "analytic-parallel",
        );
        Ok(Classification::Decided(Some(point)))
    }

    /// Test whether two live handles refer to the same definition and caches.
    /// Different allocations can still represent the same geometric point.
    pub(crate) fn shares_storage(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
    }

    /// Identify a shared definition for the lifetime of the replay walk.
    /// The caller keeps its handle alive. The address has no serialized meaning.
    pub(crate) fn replay_storage_key(&self) -> *const () {
        Arc::as_ptr(&self.data).cast()
    }

    /// Compares coordinates of two points on one zero-distance source while
    /// preserving the selected fiber that relates their parameters.
    ///
    /// Finite-envelope corner reconstruction can retain one boundary as an
    /// ordinary algebraic parameter `alpha` and the other as a selected root
    /// `u` over that same `alpha`. Expanding either point into independent
    /// Cartesian roots discards exactly that correlation. The homogeneous
    /// difference
    ///
    /// `N(u) * W(alpha) - N(alpha) * W(u)`
    ///
    /// instead lives directly in the existing `(alpha, u)` field. Both its
    /// sign and the denominator sign are construction predicates, so they are
    /// always evaluated by a STRICT pass even when the retained carrier uses
    /// APPROXIMATE_512 terminal equality policy.
    pub(in crate::bezier_offset) fn same_zero_distance_source_axis_order(
        &self,
        other: &Self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<std::cmp::Ordering>>> {
        if !policy.accepts_retained_policy(self.data.policy)
            || !policy.accepts_retained_policy(other.data.policy)
        {
            return Err(CurveError::Topology(
                "analytic source points crossed predicate policies".into(),
            ));
        }
        if self.data.parallel != other.data.parallel
            || self.data.parallel.distance().zero_status() != ZeroKnowledge::Zero
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
            || other.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
            || self.data.translation_x != other.data.translation_x
            || self.data.translation_y != other.data.translation_y
        {
            return Ok(None);
        }
        let (selected, ordinary, reverse) = match (&self.data.parameter, &other.data.parameter) {
            (
                BezierAnalyticParallelPointParameter2::SelectedFiber(selected),
                BezierAnalyticParallelPointParameter2::Bezier(BezierParameter2::Algebraic(
                    ordinary,
                )),
            ) => (selected, ordinary, false),
            (
                BezierAnalyticParallelPointParameter2::Bezier(BezierParameter2::Algebraic(
                    ordinary,
                )),
                BezierAnalyticParallelPointParameter2::SelectedFiber(selected),
            ) => (selected, ordinary, true),
            _ => return Ok(None),
        };
        if ordinary != &selected.data.authority.data.retained_parameter {
            return Ok(None);
        }

        for point in [self, other] {
            if let Classification::Uncertain(reason) = point.consume_policy(policy) {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        }
        let source = self.data.parallel.source_power_basis()?;
        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let coordinate = match axis {
            Axis2::X => source.x_numerator,
            Axis2::Y => source.y_numerator,
        };
        let numerator = bivariate_subtract(
            &bivariate_outer_product(weight, coordinate)?,
            &bivariate_outer_product(coordinate, weight)?,
        );
        let denominator = bivariate_outer_product(weight, weight)?;
        let (numerator_sign, denominator_sign) = policy.strict_predicate_pass(|| {
            Ok::<_, CurveError>((
                selected.predicate_sign(&numerator, policy)?,
                selected.predicate_sign(&denominator, policy)?,
            ))
        })?;
        let order = match (numerator_sign, denominator_sign) {
            (
                Classification::Decided(numerator),
                Classification::Decided(denominator @ (RealSign::Positive | RealSign::Negative)),
            ) => {
                let sign = if denominator == RealSign::Positive {
                    numerator
                } else {
                    match numerator {
                        RealSign::Negative => RealSign::Positive,
                        RealSign::Zero => RealSign::Zero,
                        RealSign::Positive => RealSign::Negative,
                    }
                };
                Classification::Decided(match sign {
                    RealSign::Negative => std::cmp::Ordering::Less,
                    RealSign::Zero => std::cmp::Ordering::Equal,
                    RealSign::Positive => std::cmp::Ordering::Greater,
                })
            }
            (_, Classification::Decided(RealSign::Zero)) => {
                Classification::Uncertain(UncertaintyReason::Boundary)
            }
            (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                Classification::Uncertain(reason)
            }
        };
        #[cfg(feature = "dispatch-trace")]
        if matches!(order, Classification::Decided(_)) {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-point-axis-order",
                "same-zero-distance-selected-source",
            );
        }
        Ok(Some(if reverse {
            order.map(std::cmp::Ordering::reverse)
        } else {
            order
        }))
    }

    /// Re-enters the ordinary point authority when this retained analytic
    /// point has an exact Cartesian or one-parameter algebraic form.
    ///
    /// This is a predicate-only normalization: the retained analytic point
    /// remains authoritative. Exact parameters can evaluate any regular
    /// zero-tangent-displacement parallel directly; zero-frame algebraic
    /// parameters reuse the source's one-field point image. Both avoid a
    /// second two-parallel field without weakening equality under policy.
    pub(in crate::bezier_offset) fn predicate_point_evidence(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurvePoint2>>> {
        policy.validate_retained_policy(self.data.policy)?;
        decided!(self.consume_policy(policy), Ok);
        // A zero-displacement image already has a one-field authority.
        // Warming an optional scalar view must not replace that relation in
        // later predicates that can prove more with the original root.
        if let BezierAnalyticParallelPointParameter2::Bezier(parameter) = &self.data.parameter
            && [
                self.data.parallel.distance(),
                &self.data.tangent_distance,
                &self.data.translation_x,
                &self.data.translation_y,
            ]
            .into_iter()
            .all(|value| real_sign(value, &CurveContext::STRICT) == Some(RealSign::Zero))
        {
            let source = self.data.parallel.source().to_rational_bezier()?;
            match crate::rational_bezier_general::exact_contact_point_evidence(
                &source, parameter, policy,
            )? {
                Classification::Decided(point) => return Ok(Classification::Decided(Some(point))),
                Classification::Uncertain(reason)
                    if reason == UncertaintyReason::Boundary || reason.is_resource_failure() =>
                {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => {}
            }
        }
        Ok(self
            .represented_point(policy)?
            .map(|point| point.map(CurvePoint2::from)))
    }

    /// Materializes this retained point only at a cold predicate boundary.
    ///
    /// The ordinary point authority deliberately keeps an algebraic source
    /// parameter and its positive speed radical correlated.  A line support
    /// whose other endpoint belongs to an unrelated retained carrier cannot
    /// use that compact one-field form, however.  In that case Hypersolve
    /// selects exact standalone coordinate roots under STRICT and the caller
    /// can build one complete mixed-carrier incidence tensor.  No represented
    /// coordinate is used to select a persistent geometry representation.
    /// A refused speed row or squared frame equation stops projection
    /// before either coordinate can be used as a complete point.
    pub(in crate::bezier_offset) fn represented_coordinates(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
        policy.validate_retained_policy(self.data.policy)?;
        decided!(self.consume_policy(policy), Ok);
        if matches!(
            &self.data.parameter,
            BezierAnalyticParallelPointParameter2::RecursiveProjective(_)
        ) {
            return match self.recursive_projective_point(policy)? {
                Classification::Decided(Some(point)) => point.represented_coordinates(policy),
                Classification::Decided(None) => {
                    Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                }
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            };
        }
        let source = self.data.parallel.source_power_basis()?;
        let unit = [Real::one()];
        let weight = source.weight.unwrap_or(&unit);
        let zero_frame = self.data.parallel.distance().zero_status() == ZeroKnowledge::Zero
            && self.data.tangent_distance.zero_status() == ZeroKnowledge::Zero;
        let coordinates =
            |x: Classification<AlgebraicRootRepresentation>,
             y: Classification<AlgebraicRootRepresentation>| match (x, y) {
                (Classification::Decided(x), Classification::Decided(y)) => {
                    Classification::Decided([x, y])
                }
                (Classification::Uncertain(reason), _) if reason.is_resource_failure() => {
                    Classification::Uncertain(reason)
                }
                (_, Classification::Uncertain(reason)) if reason.is_resource_failure() => {
                    Classification::Uncertain(reason)
                }
                (Classification::Uncertain(UncertaintyReason::Unsupported), _)
                | (_, Classification::Uncertain(UncertaintyReason::Unsupported)) => {
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                }
                _ => Classification::Uncertain(UncertaintyReason::Predicate),
            };
        let translated_coordinates =
            |x: AlgebraicRootRepresentation, y: AlgebraicRootRepresentation| {
                let x =
                    represented_affine_coordinate(&[(&x, &Real::one())], &self.data.translation_x);
                let y =
                    represented_affine_coordinate(&[(&y, &Real::one())], &self.data.translation_y);
                coordinates(x, y)
            };
        if let BezierAnalyticParallelPointParameter2::SelectedFiber(parameter) =
            &self.data.parameter
        {
            // Construction may use the retained-field reduction only after an
            // exact predicate proves that this rational chart is finite at the
            // selected root. APPROXIMATE_512 remains terminal equality policy,
            // never construction evidence.
            let denominator_predicate = bivariate_outer_product(&[Real::one()], weight)?;
            let denominator_nonzero = match policy.strict_predicate_pass(|| {
                parameter.predicate_sign(&denominator_predicate, policy)
            })? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => true,
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => false,
            };
            if denominator_nonzero {
                let represented_pair = |x_numerator: &[Real],
                                        y_numerator: &[Real],
                                        denominator: &[Real]|
                 -> CurveResult<
                    Classification<Option<[AlgebraicRootRepresentation; 2]>>,
                > {
                    let image = |numerator| {
                        parameter.represented_retained_field_rational_value(
                            numerator,
                            denominator,
                            policy,
                        )
                    };
                    let x = decided!(optional_specialization(image(x_numerator)?), Ok);
                    let y = decided!(optional_specialization(image(y_numerator)?), Ok);
                    Ok(Classification::Decided(x.zip(y).map(|(x, y)| [x, y])))
                };
                use crate::bezier_algebraic_image::quotient;
                use crate::bezier_power::{
                    polynomial_difference, polynomial_scaled, polynomial_sum, squared_norm,
                };
                use hypersolve::bivariate_arithmetic::polynomial_add_scaled;
                let translated_x =
                    polynomial_add_scaled(source.x_numerator, weight, &self.data.translation_x)?;
                let translated_y =
                    polynomial_add_scaled(source.y_numerator, weight, &self.data.translation_y)?;
                if zero_frame {
                    if let Some(coordinates) =
                        decided!(represented_pair(&translated_x, &translated_y, weight)?, Ok)
                    {
                        return Ok(Classification::Decided(coordinates));
                    }
                } else {
                    let (frame_tangent_x, frame_tangent_y) = self.frame_tangent_power_basis()?;
                    let speed_squared = squared_norm(frame_tangent_x, frame_tangent_y)?;
                    let speed_positive = match policy.strict_predicate_pass(|| {
                        parameter.predicate_sign(
                            &bivariate_outer_product(&[Real::one()], &speed_squared)?,
                            policy,
                        )
                    })? {
                        Classification::Decided(RealSign::Positive) => true,
                        Classification::Decided(RealSign::Zero) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                        }
                        Classification::Decided(RealSign::Negative) => {
                            return Err(CurveError::Topology(
                                "analytic point frame had negative squared speed".into(),
                            ));
                        }
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(_) => false,
                    };
                    if speed_positive {
                        let scale = |row: &[Real], factor: &Real| -> CurveResult<Vec<Real>> {
                            Ok(polynomial_scaled(
                                require_slots(storage::copy(row))?,
                                factor,
                            ))
                        };
                        let frame_x = polynomial_difference(
                            &scale(frame_tangent_x, &self.data.tangent_distance)?,
                            &scale(frame_tangent_y, self.data.parallel.distance())?,
                        )?;
                        let frame_y = polynomial_sum(
                            &scale(frame_tangent_x, self.data.parallel.distance())?,
                            &scale(frame_tangent_y, &self.data.tangent_distance)?,
                        )?;
                        let speed = policy.strict_predicate_pass(|| {
                            polynomial_square_root(&speed_squared, policy)
                        })?;
                        if let Some(speed) = decided!(optional_specialization(speed), Ok) {
                            let speed_predicate = bivariate_outer_product(&[Real::one()], &speed)?;
                            let speed = match policy.strict_predicate_pass(|| {
                                parameter.predicate_sign(&speed_predicate, policy)
                            })? {
                                Classification::Decided(RealSign::Positive) => Some(speed),
                                Classification::Decided(RealSign::Negative) => {
                                    Some(polynomial_scaled(speed, &Real::from(-1_i8)))
                                }
                                Classification::Decided(RealSign::Zero) => {
                                    return Ok(Classification::Uncertain(
                                        UncertaintyReason::Boundary,
                                    ));
                                }
                                Classification::Uncertain(reason)
                                    if reason.is_resource_failure() =>
                                {
                                    return Ok(Classification::Uncertain(reason));
                                }
                                Classification::Uncertain(_) => None,
                            };
                            if let Some(speed) = speed {
                                let denominator = require_slots(quotient::product(weight, &speed))?;
                                let numerator = |translated: &[Real], frame: &[Real]| {
                                    polynomial_sum(
                                        &require_slots(quotient::product(translated, &speed))?,
                                        &require_slots(quotient::product(weight, frame))?,
                                    )
                                };
                                let numerator_x = numerator(&translated_x, &frame_x)?;
                                let numerator_y = numerator(&translated_y, &frame_y)?;
                                if let Some(coordinates) = decided!(
                                    represented_pair(&numerator_x, &numerator_y, &denominator)?,
                                    Ok
                                ) {
                                    return Ok(Classification::Decided(coordinates));
                                }
                            }
                        }

                        let x_relation = polynomial_unit_frame_coordinate_relation(
                            &translated_x,
                            weight,
                            &frame_x,
                            &speed_squared,
                        )?;
                        let y_relation = polynomial_unit_frame_coordinate_relation(
                            &translated_y,
                            weight,
                            &frame_y,
                            &speed_squared,
                        )?;
                        let x_image = decided!(
                            parameter
                                .represented_polynomial_image_eliminant(&x_relation, policy)?,
                            Ok
                        );
                        let y_image = if x_image.is_some() {
                            decided!(
                                parameter
                                    .represented_polynomial_image_eliminant(&y_relation, policy)?,
                                Ok
                            )
                        } else {
                            None
                        };
                        if let (Some((x_coefficients, provenance)), Some((y_coefficients, _))) =
                            (x_image, y_image)
                        {
                            let mut represented_x = None;
                            let mut represented_y = None;
                            for refinement_steps in [8, 16, 32, 64, 128, 256, 512] {
                                let Some(bounds) = decided!(
                                    optional_predicate(policy.strict_predicate_pass(|| {
                                        self.conservative_bounds_refined(refinement_steps, policy)
                                    })),
                                    Ok
                                ) else {
                                    continue;
                                };
                                if represented_x.is_none()
                                    && let Some(value) = decided!(
                                        optional_predicate(represented_univariate_coordinate(
                                            &x_coefficients,
                                            bounds.min().x(),
                                            bounds.max().x(),
                                            &provenance,
                                        )),
                                        Ok
                                    )
                                {
                                    represented_x = Some(value);
                                }
                                if represented_y.is_none()
                                    && let Some(value) = decided!(
                                        optional_predicate(represented_univariate_coordinate(
                                            &y_coefficients,
                                            bounds.min().y(),
                                            bounds.max().y(),
                                            &provenance,
                                        )),
                                        Ok
                                    )
                                {
                                    represented_y = Some(value);
                                }
                                if represented_x.is_some() && represented_y.is_some() {
                                    return Ok(Classification::Decided([
                                        represented_x
                                            .take()
                                            .expect("a represented x coordinate was retained"),
                                        represented_y
                                            .take()
                                            .expect("a represented y coordinate was retained"),
                                    ]));
                                }
                            }
                        }
                    }
                }
            }
        }
        let parameter = match &self.data.parameter {
            BezierAnalyticParallelPointParameter2::Bezier(parameter) => parameter.clone(),
            BezierAnalyticParallelPointParameter2::SelectedFiber(parameter) => {
                decided!(parameter.promoted_bezier_parameter_complete(policy)?, Ok)
            }
            BezierAnalyticParallelPointParameter2::RecursiveProjective(_) => {
                unreachable!("recursive analytic points retain their projective field")
            }
        };
        let parameter = bezier_parameter_root_representation(&parameter)?;
        let tensor =
            |coefficients: &[Real]| DenseTensorPolynomial::from_axis_polynomial(2, 0, coefficients);
        let (Some(x_numerator), Some(y_numerator), Some(weight_tensor)) = (
            tensor(source.x_numerator),
            tensor(source.y_numerator),
            tensor(weight),
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let selected = std::slice::from_ref(&parameter);
        let source_x = represented_tensor_ratio(&x_numerator, &weight_tensor, selected);
        let source_y = represented_tensor_ratio(&y_numerator, &weight_tensor, selected);
        let reason = [&source_x, &source_y]
            .into_iter()
            .find_map(|value| match value {
                Classification::Decided(_) => None,
                Classification::Uncertain(reason) => Some(*reason),
            });
        let (Classification::Decided(source_x), Classification::Decided(source_y)) =
            (source_x, source_y)
        else {
            return Ok(Classification::Uncertain(
                reason.unwrap_or(UncertaintyReason::Unsupported),
            ));
        };
        if zero_frame {
            return Ok(translated_coordinates(source_x, source_y));
        }

        let (frame_tangent_x, frame_tangent_y) = self.frame_tangent_power_basis()?;
        let (Some(tangent_x), Some(tangent_y)) = (tensor(frame_tangent_x), tensor(frame_tangent_y))
        else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let tangent_x = represented_dense_value_refined(&tangent_x, selected);
        let tangent_y = represented_dense_value_refined(&tangent_y, selected);
        let reason = [&tangent_x, &tangent_y]
            .into_iter()
            .find_map(|value| match value {
                Classification::Decided(_) => None,
                Classification::Uncertain(reason) => Some(*reason),
            });
        let (Classification::Decided(tangent_x), Classification::Decided(tangent_y)) =
            (tangent_x, tangent_y)
        else {
            return Ok(Classification::Uncertain(
                reason.unwrap_or(UncertaintyReason::Unsupported),
            ));
        };
        let speed_squared = match represented_vector_dot_cross(
            &[tangent_x.clone(), tangent_y.clone()],
            &[tangent_x.clone(), tangent_y.clone()],
        ) {
            Classification::Decided([speed_squared, _]) => speed_squared,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let speed = square_root_algebraic_root_representation(&speed_squared, 1);
        let speed = match speed.status {
            AlgebraicRootSquareRootStatus::Transformed => speed
                .representation
                .expect("a represented analytic-parallel speed retains its positive root"),
            AlgebraicRootSquareRootStatus::BudgetExhausted => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            AlgebraicRootSquareRootStatus::StorageUnavailable => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            }
            AlgebraicRootSquareRootStatus::UndecidedEvidence
            | AlgebraicRootSquareRootStatus::UndecidedSign => {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
            AlgebraicRootSquareRootStatus::InvalidEvidence
            | AlgebraicRootSquareRootStatus::InvalidBranch
            | AlgebraicRootSquareRootStatus::NegativeRadicand
            | AlgebraicRootSquareRootStatus::NonzeroZeroBranch
            | AlgebraicRootSquareRootStatus::InvalidTransformedEvidence => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
        };
        let negate = |value: &AlgebraicRootRepresentation| {
            represented_affine_coordinate(&[(value, &Real::from(-1_i8))], &Real::zero())
        };
        let normal_x = match negate(&tangent_y) {
            Classification::Decided(value) => represented_ratio(&value, &speed),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        };
        let normal_y = represented_ratio(&tangent_x, &speed);
        let unit_tangent_x = represented_ratio(&tangent_x, &speed);
        let unit_tangent_y = represented_ratio(&tangent_y, &speed);
        let reason = [&normal_x, &normal_y, &unit_tangent_x, &unit_tangent_y]
            .into_iter()
            .find_map(|value| match value {
                Classification::Decided(_) => None,
                Classification::Uncertain(reason) => Some(*reason),
            });
        let (
            Classification::Decided(normal_x),
            Classification::Decided(normal_y),
            Classification::Decided(unit_tangent_x),
            Classification::Decided(unit_tangent_y),
        ) = (normal_x, normal_y, unit_tangent_x, unit_tangent_y)
        else {
            return Ok(Classification::Uncertain(
                reason.unwrap_or(UncertaintyReason::Unsupported),
            ));
        };
        let x = represented_affine_coordinate(
            &[
                (&source_x, &Real::one()),
                (&normal_x, self.data.parallel.distance()),
                (&unit_tangent_x, &self.data.tangent_distance),
            ],
            &self.data.translation_x,
        );
        let y = represented_affine_coordinate(
            &[
                (&source_y, &Real::one()),
                (&normal_y, self.data.parallel.distance()),
                (&unit_tangent_y, &self.data.tangent_distance),
            ],
            &self.data.translation_y,
        );
        Ok(coordinates(x, y))
    }

    /// Reuse exact scalar witnesses from a warm projective point or
    /// evaluate a scalar source parameter directly. A zero displacement
    /// needs no unit frame. An unresolved nonzero shift at a stationary
    /// parameter reports a boundary. A missing scalar view returns `None`.
    /// Refusal to store a cached witness, the cold source or the
    /// translated result stops the query without another projection.
    pub(crate) fn represented_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Point2>>> {
        if !policy.accepts_retained_policy(self.data.policy) {
            return Ok(Classification::Decided(None));
        }
        decided!(self.consume_policy(policy), Ok);
        if let Some(image) = self.data.recursive_projective_point.get()
            && let Some(point) = decided!(image.exact_point_with_retained_witnesses(), Ok)
        {
            return Ok(Classification::Decided(Some(point)));
        }
        let BezierAnalyticParallelPointParameter2::Bezier(BezierParameter2::Exact(parameter)) =
            &self.data.parameter
        else {
            return Ok(Classification::Decided(None));
        };
        let source = decided!(self.data.parallel.source_point_at(parameter, policy), Ok);
        let translated = |dx: Real, dy: Real| {
            Point2::try_new(source.x() + dx, source.y() + dy)
                .map(Some)
                .map_or_else(
                    crate::policy::projection_failure,
                    crate::policy::decided_after_work,
                )
        };
        if self.data.parallel.distance().zero_status() == ZeroKnowledge::Zero
            && self.data.tangent_distance.zero_status() == ZeroKnowledge::Zero
        {
            return Ok(translated(
                self.data.translation_x.clone(),
                self.data.translation_y.clone(),
            ));
        }
        let (frame_tangent_x, frame_tangent_y) = self.frame_tangent_power_basis()?;
        let tangent_x = Real::eval_poly(frame_tangent_x, parameter);
        let tangent_y = Real::eval_poly(frame_tangent_y, parameter);
        let speed_squared = &tangent_x * &tangent_x + &tangent_y * &tangent_y;
        match real_sign(&speed_squared, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "analytic point frame had negative squared speed".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let speed = speed_squared.sqrt()?;
        let frame_x = (((Real::zero() - &tangent_y) * self.data.parallel.distance()
            + &tangent_x * &self.data.tangent_distance)
            / &speed)?;
        let frame_y = ((&tangent_x * self.data.parallel.distance()
            + &tangent_y * &self.data.tangent_distance)
            / speed)?;
        Ok(translated(
            frame_x + &self.data.translation_x,
            frame_y + &self.data.translation_y,
        ))
    }

    /// Add a world-space shift without changing the selected root or frame.
    /// Preserve the construction policy across observations and discard
    /// both coordinate caches because their values refer to the old point.
    pub(in crate::bezier_offset) fn translated(
        &self,
        delta_x: &Real,
        delta_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        policy.validate_retained_policy(self.data.policy)?;
        Ok(Self {
            data: Arc::new(BezierAnalyticParallelPointData2 {
                parallel: self.data.parallel.clone(),
                parameter: self.data.parameter.clone(),
                frame_tangent: self.data.frame_tangent.clone(),
                tangent_distance: self.data.tangent_distance.clone(),
                translation_x: &self.data.translation_x + delta_x,
                translation_y: &self.data.translation_y + delta_y,
                policy: policy.retained_object_policy_with_dependencies([self.data.policy]),
                bounds_cache: Mutex::new(None),
                recursive_projective_point: OnceLock::new(),
            }),
        })
    }

    /// Enclose the displaced point at the requested parameter refinement.
    /// A box computed with the same policy at equal or greater depth may
    /// answer directly. Only a completed enclosure can replace the cache.
    pub(crate) fn conservative_bounds_refined(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        decided!(self.consume_policy(policy));
        if let Ok(cache) = self.data.bounds_cache.lock()
            && let Some((cached_policy, cached_steps, bounds)) = cache.as_ref()
            && cached_policy == policy
            && *cached_steps >= refinement_steps
        {
            return Classification::Decided(bounds.clone());
        }
        let result = self.conservative_bounds_at_refinement(refinement_steps, policy);
        if let Classification::Decided(bounds) = &result
            && let Ok(mut cache) = self.data.bounds_cache.lock()
            && cache
                .as_ref()
                .is_none_or(|(cached_policy, cached_steps, _)| {
                    cached_policy != policy || *cached_steps <= refinement_steps
                })
        {
            *cache = Some((*policy, refinement_steps, bounds.clone()));
        }
        result
    }

    /// Recomputes the requested enclosure from the retained definition.
    /// Display projection needs this reproducible refinement sequence: a
    /// stronger cached predicate bound must not change its chosen midpoint.
    pub(crate) fn conservative_bounds_at_refinement(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        decided!(self.consume_policy(policy));
        classification_after_work(match &self.data.parameter {
            BezierAnalyticParallelPointParameter2::Bezier(parameter) => {
                let parameter = decided!(
                    parameter
                        .clone()
                        .refined_isolating_interval(refinement_steps, policy)
                        .unwrap_or_else(crate::policy::projection_failure)
                );
                retained_analytic_parallel_point_bounds_at_bezier_parameter(self, &parameter)
            }
            BezierAnalyticParallelPointParameter2::SelectedFiber(parameter) => {
                let parameter = match parameter.refined(refinement_steps, policy) {
                    Ok(Classification::Decided(parameter)) => parameter,
                    Ok(Classification::Uncertain(reason)) => {
                        return Classification::Uncertain(reason);
                    }
                    Err(_) => {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                };
                analytic_parallel_point_bounds_over_interval_with_tangent(
                    &self.data.parallel,
                    &RealInterval {
                        lower: parameter.root().lower.clone(),
                        upper: parameter.root().upper.clone(),
                    },
                    self.data
                        .frame_tangent
                        .as_ref()
                        .map(|tangent| (&tangent.x[..], &tangent.y[..])),
                    &self.data.tangent_distance,
                    &self.data.translation_x,
                    &self.data.translation_y,
                )
            }
            BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) => {
                let parameter = match parameter.refined(refinement_steps, policy) {
                    Ok(Classification::Decided(parameter)) => parameter,
                    Ok(Classification::Uncertain(reason)) => {
                        return Classification::Uncertain(reason);
                    }
                    Err(_) => {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                };
                let (lower, upper) = parameter.isolating_bounds();
                analytic_parallel_point_bounds_over_interval_with_tangent(
                    &self.data.parallel,
                    &RealInterval {
                        lower: lower.clone(),
                        upper: upper.clone(),
                    },
                    self.data
                        .frame_tangent
                        .as_ref()
                        .map(|tangent| (&tangent.x[..], &tangent.y[..])),
                    &self.data.tangent_distance,
                    &self.data.translation_x,
                    &self.data.translation_y,
                )
            }
        })
    }

    /// Compare a single coordinate with a scalar. Try bounded enclosures,
    /// then an exact source residual and finally deeper enclosures. Only a
    /// permitted terminal comparison can qualify an unresolved overlap.
    pub(in crate::bezier_offset) fn axis_coordinate_order_to_real(
        &self,
        axis: Axis2,
        value: &Real,
        policy: &CurveContext,
    ) -> Classification<std::cmp::Ordering> {
        decided!(self.consume_policy(policy));
        let bounded = policy.bounded_exact_predicate_pass(|| {
            retained_bounds_axis_order_to_real(
                |steps| self.conservative_bounds_refined(steps, policy),
                axis,
                value,
                policy,
            )
        });
        if bounded.is_decided() || bounded.is_resource_failure() {
            return bounded;
        }
        if let Some(sign) = decided!(optional_coordinate_proof(
            policy.strict_predicate_pass(|| self.axis_residual_sign(axis, value, policy))
        )) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "analytic-parallel-axis-order",
                "retained-parameter-sign",
            );
            return Classification::Decided(match sign {
                RealSign::Negative => std::cmp::Ordering::Less,
                RealSign::Zero => std::cmp::Ordering::Equal,
                RealSign::Positive => std::cmp::Ordering::Greater,
            });
        }
        retained_bounds_axis_order_to_real(
            |refinement_steps| self.conservative_bounds_refined(refinement_steps, policy),
            axis,
            value,
            policy,
        )
    }

    /// Compares a rational source image at a locally retained root with a
    /// point already expressible in that root's coefficient field. The
    /// homogeneous difference is a polynomial in the selected parameter;
    /// its defining relation and source pole proof remain authoritative.
    pub(in crate::bezier_offset) fn retained_parameter_axis_order_to_point(
        &self,
        other: &CurvePoint2,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<std::cmp::Ordering>>> {
        if !policy.accepts_retained_policy(self.data.policy)
            || self.data.parallel.distance().zero_status() != ZeroKnowledge::Zero
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
        {
            return Ok(Classification::Decided(None));
        }
        let BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) =
            &self.data.parameter
        else {
            return Ok(Classification::Decided(None));
        };
        let Some(authority) = parameter.polynomial_authority() else {
            return Ok(Classification::Decided(None));
        };
        decided!(self.consume_policy(policy), Ok);
        decided!(other.validate_image(policy)?, Ok);
        // Only import the older point. Requiring a common field containing
        // the query's Cartesian image would first forget the very local
        // root/coefficient relation this predicate is meant to preserve.
        let other_source = match policy
            .bounded_exact_predicate_pass(|| recursive_projective_point_source(other, policy))?
        {
            Classification::Decided(Some(source)) => source,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let Some(other_coordinates) = decided!(
            recursive_projective_point_source_in_field(&authority.field, &other_source),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let other_weight_sign = match recursive_projective_evidence_denominator_sign(other, policy)?
        {
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let source = self.data.parallel.source_power_basis()?;
        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let weight_sign = match self.parameter_polynomial_sign(weight, policy)? {
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let (coordinate, translation, other_coordinate) = match axis {
            Axis2::X => (
                source.x_numerator,
                &self.data.translation_x,
                &other_coordinates.x,
            ),
            Axis2::Y => (
                source.y_numerator,
                &self.data.translation_y,
                &other_coordinates.y,
            ),
        };
        let coordinate = polynomial_add(coordinate, &polynomial_scale(weight, translation));
        let zero = Real::zero();
        let difference = decided!(
            optional_recursive_image(crate::storage::collect_proof(
                (0..coordinate.len().max(weight.len())).map(|power| {
                    other_coordinates
                        .denominator
                        .scale(coordinate.get(power).unwrap_or(&zero))?
                        .subtract(&other_coordinate.scale(weight.get(power).unwrap_or(&zero))?)
                })
            )),
            Ok
        );
        let Some(difference) = difference else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        Ok(parameter
            .recursive_polynomial_sign(&difference, policy)?
            .map(|sign| {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-point-axis-order",
                    "retained-coefficient-field",
                );
                Some(
                    match product_sign(sign, product_sign(weight_sign, other_weight_sign)) {
                        RealSign::Negative => std::cmp::Ordering::Less,
                        RealSign::Zero => std::cmp::Ordering::Equal,
                        RealSign::Positive => std::cmp::Ordering::Greater,
                    },
                )
            }))
    }

    /// Evaluate a power-basis sign in the retained parameter chart.
    /// Use the selected fiber as the second variable or replay the recursive
    /// root's own predicate. No coordinate or speed root is needed.
    pub(in crate::bezier_offset) fn parameter_polynomial_sign(
        &self,
        polynomial: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        match &self.data.parameter {
            BezierAnalyticParallelPointParameter2::Bezier(parameter) => {
                signed_coefficients_at_parameter(polynomial, parameter, policy)
            }
            BezierAnalyticParallelPointParameter2::SelectedFiber(parameter) => parameter
                .predicate_sign(
                    &bivariate_outer_product(&[Real::one()], polynomial)?,
                    policy,
                ),
            BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) => {
                parameter.polynomial_sign(polynomial, policy)
            }
        }
    }

    /// Signs one coordinate minus `value` in the source parameter field.
    /// For A/W + B/sqrt(S), the numerator is A*sqrt(S) + B*W and the
    /// denominator has the sign of W. Neither coordinate needs publication.
    pub(in crate::bezier_offset) fn axis_residual_sign(
        &self,
        axis: Axis2,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let (a, b) = match axis {
            Axis2::X => (Real::one(), Real::zero()),
            Axis2::Y => (Real::zero(), Real::one()),
        };
        self.linear_residual_sign(&a, &b, value, policy)
    }

    /// Signs a*x+b*y-value before adjoining independent Cartesian roots.
    /// The same positive-speed and denominator proof serves axis queries.
    pub(in crate::bezier_offset) fn linear_residual_sign(
        &self,
        a: &Real,
        b: &Real,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        policy.validate_retained_policy(self.data.policy)?;
        decided!(self.consume_policy(policy), Ok);
        let source = self.data.parallel.source_power_basis()?;
        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let weight_sign = match self.parameter_polynomial_sign(weight, policy)? {
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let axis = if a == &Real::one() && b.zero_status() == ZeroKnowledge::Zero {
            Some(Axis2::X)
        } else if b == &Real::one() && a.zero_status() == ZeroKnowledge::Zero {
            Some(Axis2::Y)
        } else {
            None
        };
        let (coordinate, translation) = match axis {
            Some(Axis2::X) => (
                std::borrow::Cow::Borrowed(source.x_numerator),
                self.data.translation_x.clone(),
            ),
            Some(Axis2::Y) => (
                std::borrow::Cow::Borrowed(source.y_numerator),
                self.data.translation_y.clone(),
            ),
            None => (
                std::borrow::Cow::Owned(polynomial_add(
                    &polynomial_scale(source.x_numerator, a),
                    &polynomial_scale(source.y_numerator, b),
                )),
                Real::dot2_refs([a, b], [&self.data.translation_x, &self.data.translation_y]),
            ),
        };
        let rational = polynomial_add(
            &coordinate,
            &polynomial_scale(weight, &(translation - value)),
        );
        if self.data.parallel.distance().zero_status() == ZeroKnowledge::Zero
            && self.data.tangent_distance.zero_status() == ZeroKnowledge::Zero
        {
            return Ok(self
                .parameter_polynomial_sign(&rational, policy)?
                .map(|sign| product_sign(sign, weight_sign)));
        }
        let (tangent_x, tangent_y) = self.frame_tangent_power_basis()?;
        let frame_coordinate = match axis {
            Some(Axis2::X) => polynomial_subtract(
                &polynomial_scale(tangent_x, &self.data.tangent_distance),
                &polynomial_scale(tangent_y, self.data.parallel.distance()),
            ),
            Some(Axis2::Y) => polynomial_add(
                &polynomial_scale(tangent_x, self.data.parallel.distance()),
                &polynomial_scale(tangent_y, &self.data.tangent_distance),
            ),
            None => polynomial_add(
                &polynomial_scale(
                    tangent_x,
                    &Real::dot2_refs(
                        [a, b],
                        [&self.data.tangent_distance, self.data.parallel.distance()],
                    ),
                ),
                &polynomial_scale(
                    tangent_y,
                    &Real::diff_of_products(
                        b,
                        &self.data.tangent_distance,
                        a,
                        self.data.parallel.distance(),
                    ),
                ),
            ),
        };
        let speed_squared = polynomial_add(
            &polynomial_multiply(tangent_x, tangent_x),
            &polynomial_multiply(tangent_y, tangent_y),
        );
        Ok(self
            .parameter_radical_sum_sign(
                &rational,
                &polynomial_multiply(weight, &frame_coordinate),
                &speed_squared,
                policy,
            )?
            .map(|sign| product_sign(sign, weight_sign)))
    }

    /// Signs `|point - self|^2 - radius_squared` in the retained source
    /// parameter field without adjoining the source-speed square root.
    pub(in crate::bezier_offset) fn circle_residual_sign_to_exact(
        &self,
        point: &Point2,
        radius_squared: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        policy.validate_retained_policy(self.data.policy)?;
        decided!(self.consume_policy(policy), Ok);
        let source = self.data.parallel.source_power_basis()?;
        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let translated_x = point.x() - &self.data.translation_x;
        let translated_y = point.y() - &self.data.translation_y;
        let delta_x =
            polynomial_subtract(&polynomial_scale(weight, &translated_x), source.x_numerator);
        let delta_y =
            polynomial_subtract(&polynomial_scale(weight, &translated_y), source.y_numerator);
        let normal_distance = self.data.parallel.distance();
        let tangent_distance = &self.data.tangent_distance;
        let constant = normal_distance * normal_distance + tangent_distance * tangent_distance
            - radius_squared;
        let rational = polynomial_add(
            &polynomial_add(
                &polynomial_multiply(&delta_x, &delta_x),
                &polynomial_multiply(&delta_y, &delta_y),
            ),
            &polynomial_scale(&polynomial_multiply(weight, weight), &constant),
        );
        match self.parameter_polynomial_sign(weight, policy)? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        if normal_distance.zero_status() == ZeroKnowledge::Zero
            && tangent_distance.zero_status() == ZeroKnowledge::Zero
        {
            // A finite source point remains valid at a stationary parameter;
            // a zero displacement does not require a unit tangent there.
            return self.parameter_polynomial_sign(&rational, policy);
        }
        let (frame_tangent_x, frame_tangent_y) = self.frame_tangent_power_basis()?;
        let frame_x = polynomial_subtract(
            &polynomial_scale(frame_tangent_x, tangent_distance),
            &polynomial_scale(frame_tangent_y, normal_distance),
        );
        let frame_y = polynomial_add(
            &polynomial_scale(frame_tangent_x, normal_distance),
            &polynomial_scale(frame_tangent_y, tangent_distance),
        );
        let radical = polynomial_scale(
            &polynomial_multiply(
                weight,
                &polynomial_add(
                    &polynomial_multiply(&delta_x, &frame_x),
                    &polynomial_multiply(&delta_y, &frame_y),
                ),
            ),
            &Real::from(-2_i8),
        );
        let speed_squared = polynomial_add(
            &polynomial_multiply(frame_tangent_x, frame_tangent_x),
            &polynomial_multiply(frame_tangent_y, frame_tangent_y),
        );
        self.parameter_radical_sum_sign(&rational, &radical, &speed_squared, policy)
    }

    /// Signs A*sqrt(S) + B in the retained parameter field, selecting S > 0
    /// before squaring. Axis and circle predicates share this replay; equal
    /// magnitudes with equal signs never become a false conjugate-sheet zero.
    pub(in crate::bezier_offset) fn parameter_radical_sum_sign(
        &self,
        rational: &[Real],
        radical: &[Real],
        speed_squared: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let sign = |polynomial: &[Real]| self.parameter_polynomial_sign(polynomial, policy);
        let speed_sign = decided!(sign(speed_squared)?, Ok);
        match speed_sign {
            RealSign::Positive => {}
            RealSign::Zero => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            RealSign::Negative => {
                return Err(CurveError::Topology(
                    "analytic-parallel point had negative source speed squared".into(),
                ));
            }
        }

        let rational_sign = decided!(sign(rational)?, Ok);
        let radical_sign = decided!(sign(radical)?, Ok);
        two_term_sign(rational_sign, radical_sign, || {
            let magnitude = polynomial_subtract(
                &polynomial_multiply(&polynomial_multiply(rational, rational), speed_squared),
                &polynomial_multiply(radical, radical),
            );
            sign(&magnitude)
        })
    }

    /// Compares through the source circle and one coordinate. On a circle,
    /// fixing one coordinate and the sign of the other radial coordinate
    /// uniquely selects a point. This keeps irrational source coefficients
    /// and selected parameters in their existing field.
    pub(in crate::bezier_offset) fn rational_circle_source_point_equality(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Option<bool>> {
        if !self.consume_policy(policy).is_decided()
            || self.data.parallel.distance().zero_status() != ZeroKnowledge::Zero
            || self.data.tangent_distance.zero_status() != ZeroKnowledge::Zero
        {
            return Ok(None);
        }
        let BezierParallelSource2::Rational(source) = self.data.parallel.source() else {
            return Ok(None);
        };
        let Classification::Decided(Some(circle)) =
            crate::arc_bezier::rational_bezier_circular_arc(source, policy)?
        else {
            return Ok(None);
        };
        let point = point.translated(-&self.data.translation_x, -&self.data.translation_y);
        match crate::classify::is_zero(
            &(point.distance_squared(circle.center()) - circle.radius_squared_ref()),
            policy,
        ) {
            Some(true) => {}
            Some(false) => return Ok(Some(false)),
            None => return Ok(None),
        }
        let basis = source.homogeneous_power_basis()?;
        let sign = |polynomial: &[Real]| self.parameter_polynomial_sign(polynomial, policy);
        let Classification::Decided(weight_sign @ (RealSign::Positive | RealSign::Negative)) =
            sign(&basis.weight)?
        else {
            return Ok(None);
        };
        for (coordinate, value, other, other_value, center) in [
            (
                &basis.x_numerator,
                point.x(),
                &basis.y_numerator,
                point.y(),
                circle.center().y(),
            ),
            (
                &basis.y_numerator,
                point.y(),
                &basis.x_numerator,
                point.x(),
                circle.center().x(),
            ),
        ] {
            if sign(&polynomial_subtract(
                coordinate,
                &polynomial_scale(&basis.weight, value),
            ))? != Classification::Decided(RealSign::Zero)
            {
                continue;
            }
            let Some(expected) = real_sign(&(other_value - center), policy) else {
                continue;
            };
            if let Classification::Decided(actual) = sign(&polynomial_subtract(
                other,
                &polynomial_scale(&basis.weight, center),
            ))? {
                return Ok(Some(product_sign(actual, weight_sign) == expected));
            }
        }
        Ok(None)
    }

    /// At one shared source parameter, tangent/normal displacement is the
    /// linear map `a I + d J` applied to the unit tangent. It is injective
    /// unless both displacements vanish. Compare the two unit directions in
    /// that parameter's field, including raw and reduced hodographs, without
    /// reconstructing a global parameter or either Cartesian coordinate.
    pub(in crate::bezier_offset) fn shared_parameter_point_equality(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<bool>>> {
        if self.data.parallel != other.data.parallel
            || self.data.tangent_distance != other.data.tangent_distance
            || self.data.translation_x != other.data.translation_x
            || self.data.translation_y != other.data.translation_y
            || !policy.accepts_retained_policy(self.data.policy)
            || !policy.accepts_retained_policy(other.data.policy)
        {
            return Ok(Classification::Decided(None));
        }
        decided!(self.consume_policy(policy), Ok);
        decided!(other.consume_policy(policy), Ok);
        policy.strict_predicate_pass(|| {
            if self.data.parameter != other.data.parameter {
                match self
                    .data
                    .parameter
                    .curve_parameter()
                    .same_value(&other.data.parameter.curve_parameter(), policy)?
                {
                    Classification::Decided(true) => {}
                    // A source can visit one point at distinct parameters.
                    // Only equality is a point certificate here.
                    Classification::Decided(false) => return Ok(Classification::Decided(None)),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let distance = self.data.parallel.distance();
            let tangent = &self.data.tangent_distance;
            let displacement_squared = distance * distance + tangent * tangent;
            if displacement_squared.zero_status() == ZeroKnowledge::Zero {
                return Ok(Classification::Decided(Some(true)));
            }
            let (first_x, first_y) = self.frame_tangent_power_basis()?;
            let (second_x, second_y) = other.frame_tangent_power_basis()?;
            let cross = polynomial_subtract(
                &polynomial_multiply(first_x, second_y),
                &polynomial_multiply(first_y, second_x),
            );
            let same_direction = match self.parameter_polynomial_sign(&cross, policy)? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => false,
                Classification::Decided(RealSign::Zero) => {
                    let dot = polynomial_add(
                        &polynomial_multiply(first_x, second_x),
                        &polynomial_multiply(first_y, second_y),
                    );
                    match self.parameter_polynomial_sign(&dot, policy)? {
                        Classification::Decided(RealSign::Positive) => true,
                        Classification::Decided(RealSign::Negative) => false,
                        // A zero frame has no unit direction. Its one-sided
                        // source-cusp meaning belongs to its retained frame.
                        Classification::Decided(RealSign::Zero) => {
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
            if same_direction {
                return Ok(Classification::Decided(Some(true)));
            }
            Ok(match real_sign(&displacement_squared, policy) {
                Some(RealSign::Zero) => Classification::Decided(Some(true)),
                Some(RealSign::Positive) => Classification::Decided(Some(false)),
                _ => Classification::Uncertain(UncertaintyReason::RealSign),
            })
        })
    }

    /// Compare the represented position using identity, a common parameter
    /// and unit frame, or exact similarity transport before importing a joint
    /// field. If none decides, use the retained point refinement protocol.
    /// A resource refusal ends the search.
    pub(crate) fn same_point_evidence(
        &self,
        other: &CurvePoint2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        decided!(self.consume_policy(policy));
        match other.validate_image(policy) {
            Ok(valid) => decided!(valid),
            Err(CurveError::Blocked { reason }) => {
                return Classification::Uncertain(reason);
            }
            Err(_) => return Classification::Uncertain(UncertaintyReason::Predicate),
        }
        if let CurvePoint2(CurvePointData2::AnalyticParallel(other)) = other {
            if self == other {
                return Classification::Decided(true);
            }
            if let Some(Some(equal)) = decided!(optional_coordinate_proof(
                self.shared_parameter_point_equality(other, policy)
            )) {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "analytic-point-equality",
                    "shared-parameter-unit-directions",
                );
                return Classification::Decided(equal);
            }
        }
        // Transporting a source and then evaluating its retained parameter
        // has the same meaning as transporting the selected point. Reuse
        // that relation before reconstructing the parameter's global field.
        if let CurvePoint2(CurvePointData2::Similarity(image)) = other
            && let CurvePoint2(CurvePointData2::AnalyticParallel(source)) = &image.data.source
            && policy.accepts_retained_policy(image.data.policy)
            && policy.accepts_retained_policy(source.data.policy)
            && policy.accepts_retained_policy(self.data.policy)
            && self.data.parameter == source.data.parameter
            && self.data.frame_tangent.is_none()
            && source.data.frame_tangent.is_none()
            && self.data.tangent_distance
                == &source.data.tangent_distance * image.data.transform.scale()
            && let Ok(parallel) = source
                .data
                .parallel
                .transform_similarity(&image.data.transform)
            && self.data.parallel == parallel
        {
            let (x, y) = image.data.transform.transform_vector_coordinates(
                &source.data.translation_x,
                &source.data.translation_y,
            );
            if self.data.translation_x == x && self.data.translation_y == y {
                return Classification::Decided(true);
            }
        }
        // A represented parameter still owns a source map whose coefficients
        // may cancel before evaluation. All parameter forms reuse that map
        // and its positive-speed frame in the shared field; independently
        // materialized coordinates are only a later fallback.
        let retained = CurvePoint2::from(self.clone());
        if let Some(Some(equal)) = decided!(optional_coordinate_proof(
            recursive_projective_point_evidence_equality(&retained, other, policy)
        )) {
            return Classification::Decided(equal);
        }
        retained_point_evidence_equality_by_refinement(&retained, other, policy)
    }
}
