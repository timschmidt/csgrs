//! Exact carrier-pair contact, overlap and blocker kernels.

use super::*;

use crate::error::optional_exact_proof;

/// Exercise the Boolean fallback boundary with the exact typed outcome produced by
/// native pair preparation or replay. The family order identifies the original pair.
#[cfg(test)]
#[test]
fn native_pair_fallback_preserves_resource_and_validation_errors() {
    let region = super::certified_successor_tests::square_region(0, 0, 2, 2);
    let context =
        CurveRegionBooleanContext::try_new(&region, &region, &CurveContext::STRICT).unwrap();
    let pair = context
        .data
        .pairs
        .first()
        .expect("coincident squares have candidate pairs");
    let error = |reason| {
        ExactCurveError::blocked_pair(
            CurveOperation2::Intersection,
            CurveFamily2::RationalBezier,
            CurveFamily2::Line,
            reason,
        )
    };
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        assert_eq!(
            context.optional_pair_decision::<bool>(pair, Classification::Uncertain(reason)),
            Err(context.blocked_pair(pair, reason))
        );
        assert_eq!(
            context.optional_carrier_predicate::<bool>(
                pair,
                pair.first_carrier_index,
                Err(CurveError::Blocked { reason }),
            ),
            Err(context.blocked_pair(pair, reason))
        );
        let refusal = error(reason);
        assert_eq!(
            optional_exact_proof::<()>(Err(refusal.clone())),
            Err(refusal)
        );
    }
    assert_eq!(
        context.optional_carrier_predicate::<bool>(
            pair,
            pair.first_carrier_index,
            Err(CurveError::IncompatiblePredicatePolicy),
        ),
        Err(context.invalid(
            pair.first_carrier_index,
            CurveError::IncompatiblePredicatePolicy
        ))
    );
    let invalid = ExactCurveError::invalid(
        CurveOperation2::Intersection,
        CurveFamily2::Line,
        CurveError::InvalidCurveRange,
    );
    assert_eq!(
        optional_exact_proof::<()>(Err(invalid.clone())),
        Err(invalid)
    );
    assert_eq!(
        optional_exact_proof::<()>(Err(error(UncertaintyReason::RealSign))),
        Ok(None)
    );
    assert_eq!(optional_exact_proof(Ok(7)), Ok(Some(7)));
    assert_eq!(
        context.optional_pair_decision::<bool>(
            pair,
            Classification::Uncertain(UncertaintyReason::Ordering)
        ),
        Ok(None)
    );
    assert_eq!(
        context.optional_pair_decision(pair, Classification::Decided(false)),
        Ok(Some(false))
    );
}

/// An optional bound can cheaply decide disjointness after an earlier refinement
/// was refused. Preserve the original pair's work failure on both success and
/// ordinary predicate decline, then accept the same bound in a fresh scope.
#[cfg(test)]
#[test]
fn optional_pair_bounds_preserve_enclosing_denial() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let region = super::certified_successor_tests::square_region(0, 0, 2, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new(&region, &region, &policy).unwrap();
        let pair = context.data.pairs.first().unwrap();
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            for bounds in [
                Classification::Decided(false),
                Classification::Uncertain(UncertaintyReason::Ordering),
            ] {
                assert_eq!(
                    context.optional_pair_decision(pair, bounds),
                    Err(context.blocked_pair(pair, UncertaintyReason::BudgetExhausted))
                );
            }
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(
            with_budget(WorkBudget::ZERO, || context
                .optional_pair_decision(pair, Classification::Decided(false)))
            .result
            .unwrap(),
            Ok(Some(false))
        );
    }
}

/// A geometric decline needs its own slot. Cancelling that reservation
/// blocks the original pair before a fallback or empty result can escape.
#[cfg(test)]
#[test]
fn pair_blocker_slot_refusal_cancellation_and_retry() {
    let region = super::certified_successor_tests::square_region(0, 0, 2, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new(&region, &region, &policy).unwrap();
        let pair = &context.data.pairs[0];
        let query = || context.uncertain_pair(pair, UncertaintyReason::Ordering);
        let denied = context.blocked_pair(pair, UncertaintyReason::BudgetExhausted);
        let storage = context.blocked_pair(pair, UncertaintyReason::StorageUnavailable);
        crate::test_support::after_denial(|| assert_eq!(query().unwrap_err(), denied));
        assert_eq!(
            storage::with_refused_workspace(1, 0, query).unwrap_err(),
            storage
        );
        let token = crate::CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let result = storage::interrupt_workspace(1, 0, Some(token.clone()), query);
                assert_eq!(result.unwrap_err(), denied);
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let result = query().unwrap();
        assert!(result.contacts.is_empty() && result.overlaps.is_empty());
        assert_eq!(
            result.blockers,
            [RegionPairBlocker::Uncertain(UncertaintyReason::Ordering)]
        );
    }
}

/// A shared point image can coincide with incomplete replay. Preserve
/// both reasons in topology order and reject a refused diagnostic list.
#[cfg(test)]
#[test]
fn parallel_pair_blocker_lists() {
    let region = super::certified_successor_tests::square_region(0, 0, 2, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new(&region, &region, &policy).unwrap();
        let pair = &context.data.pairs[0];
        for point in [false, true] {
            for incomplete in [false, true] {
                let query = || context.parallel_blockers(pair, point, incomplete);
                let count = usize::from(point) + usize::from(incomplete);
                if count > 0 {
                    assert_eq!(
                        storage::refuse_workspace_for::<RegionPairBlocker, _>(count, query)
                            .unwrap_err(),
                        context.blocked_pair(pair, UncertaintyReason::StorageUnavailable)
                    );
                }
                let mut blockers = query().unwrap().into_iter();
                if point {
                    assert_eq!(
                        blockers.next(),
                        Some(RegionPairBlocker::PointImageParameterComponent)
                    );
                }
                if incomplete {
                    assert_eq!(blockers.next(), Some(RegionPairBlocker::IncompleteReplay));
                }
                assert_eq!(blockers.next(), None);
            }
        }
    }
}

impl<'a> CurveRegionBooleanContext<'a> {
    /// Recover the common loop endpoint’s scalar parallel parameter and signed crossing
    /// against the supporting line. At tangency a nonzero dot product establishes a usable
    /// direction. An undecided geometric relation leaves the univariate query to find the root.
    pub(super) fn authored_parallel_support_contact(
        &self,
        pair: &RegionCarrierPair,
        parallel: &BezierParallel2,
        parallel_index: usize,
        direction_x: &Real,
        direction_y: &Real,
        regular_range: Option<&CurveParameterRange2>,
    ) -> ExactCurveResult<Option<(Real, RealSign)>> {
        let Some((first_at_start, second_at_start)) = self
            .authored_carrier_shared_endpoints(pair.first_carrier_index, pair.second_carrier_index)
        else {
            return Ok(None);
        };
        let parallel_at_start = if parallel_index == pair.first_carrier_index {
            first_at_start
        } else {
            second_at_start
        };
        let Some(parameter) = (if parallel_at_start {
            carrier_traversal_start(&self.data.carriers[parallel_index])
        } else {
            carrier_traversal_end(&self.data.carriers[parallel_index])
        })
        .scalar()
        .cloned() else {
            return Ok(None);
        };
        let tangent_relation = match regular_range {
            Some(range) => parallel.vector_tangent_cross_and_dot_signs_on_regular_range(
                &parameter.clone().into(),
                direction_x,
                direction_y,
                range,
                &self.data.policy,
            ),
            None => parallel.vector_tangent_cross_and_dot_signs(
                &parameter.clone().into(),
                direction_x,
                direction_y,
                &self.data.policy,
            ),
        }
        .map_err(|cause| self.invalid(parallel_index, cause))?;
        let Some((cross, dot)) = self.optional_pair_decision(pair, tangent_relation)? else {
            return Ok(None);
        };
        Ok((cross != RealSign::Zero || dot != RealSign::Zero).then_some((parameter, cross)))
    }

    /// Exact endpoint images supplied by adjacent affine-line carriers of a
    /// certified loop, paired with this carrier's original trim parameters.
    /// A refused endpoint blocks this pair before another image can replace it.
    fn authored_neighbor_endpoint_images(
        &self,
        pair: &RegionCarrierPair,
        carrier_index: usize,
    ) -> ExactCurveResult<Vec<(CurveParameter2, crate::Point2)>> {
        let carrier = &self.data.carriers[carrier_index];
        let mut result = Vec::new();
        for (neighbor_index, neighbor) in self.data.carriers.iter().enumerate() {
            let Some((at_start, neighbor_at_start)) =
                self.authored_carrier_shared_endpoints(carrier_index, neighbor_index)
            else {
                continue;
            };
            let CurveSupport2::Bezier(BezierSubcurve2::Quadratic(curve)) = &neighbor.geometry
            else {
                continue;
            };
            if curve.retained_exact_line_image().is_none() {
                continue;
            }
            let neighbor_parameter = if neighbor_at_start {
                carrier_traversal_start(neighbor)
            } else {
                carrier_traversal_end(neighbor)
            };
            let Some(endpoint) = self
                .optional_pair_decision(
                    pair,
                    exact_carrier_point(
                        neighbor,
                        neighbor_parameter,
                        &self.data.policy.strict_counterpart(),
                    ),
                )?
                .flatten()
            else {
                continue;
            };
            let parameter = if at_start {
                carrier_traversal_start(carrier)
            } else {
                carrier_traversal_end(carrier)
            };
            self.require_pair_value(
                pair,
                storage::push(&mut result, (parameter.clone(), endpoint)),
            )?;
        }
        Ok(result)
    }

    /// The certified loop equates adjacent traversal endpoints. Recover the
    /// original parameter from a represented neighbor instead of inverting
    /// a newly materialized point at the same vertex.
    fn authored_neighbor_parameter_at_point(
        &self,
        pair: &RegionCarrierPair,
        carrier_index: usize,
        point: &crate::Point2,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        let mut result = None;
        for (parameter, endpoint) in self.authored_neighbor_endpoint_images(pair, carrier_index)? {
            if endpoint != *point {
                continue;
            }
            if result
                .as_ref()
                .is_some_and(|previous| previous != &parameter)
            {
                return Ok(None);
            }
            result = Some(parameter);
        }
        Ok(result)
    }

    /// Preserve geometric classifications for the caller's fallback rules. A refused
    /// proof belongs to this operand pair and ends discovery, including when a nested
    /// predicate returned a value after its surrounding work scope was exhausted.
    fn pair_classification<T>(
        &self,
        pair: &RegionCarrierPair,
        decision: Classification<T>,
    ) -> ExactCurveResult<Classification<T>> {
        match crate::policy::classification_after_work(decision) {
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                Err(self.blocked_pair(pair, reason))
            }
            decision => Ok(decision),
        }
    }

    /// A pair specialization may decline an undecided geometric fact. Attribute a denied
    /// resource to the original Boolean pair before the general kernel can run.
    fn optional_pair_decision<T>(
        &self,
        pair: &RegionCarrierPair,
        decision: Classification<T>,
    ) -> ExactCurveResult<Option<T>> {
        match self.pair_classification(pair, decision)? {
            Classification::Decided(value) => Ok(Some(value)),
            Classification::Uncertain(_) => Ok(None),
        }
    }

    /// Recover a pair predicate from a fallible kernel. Resource refusals
    /// from either channel go through the same pair classification. Other
    /// projection errors identify the offending carrier and retain their
    /// original blocking or invalid status.
    fn pair_predicate_input<T>(
        &self,
        carrier_index: usize,
        result: CurveResult<Classification<T>>,
    ) -> ExactCurveResult<Classification<T>> {
        match result {
            Ok(decision) => Ok(decision),
            Err(cause) => match self.invalid(carrier_index, cause) {
                ExactCurveError::Blocked(blocker) if blocker.reason().is_resource_failure() => {
                    Ok(Classification::Uncertain(blocker.reason()))
                }
                error => Err(error),
            },
        }
    }

    /// Decline an optional pair proof only for geometric uncertainty.
    fn optional_carrier_predicate<T>(
        &self,
        pair: &RegionCarrierPair,
        carrier_index: usize,
        result: CurveResult<Classification<T>>,
    ) -> ExactCurveResult<Option<T>> {
        self.optional_pair_decision(pair, self.pair_predicate_input(carrier_index, result)?)
    }

    /// Reserve slots for a single pair before retaining a prefix of its evidence.
    /// Poll after the reservation so cancellation cannot publish the list.
    /// Element internals may need further storage.
    fn pair_workspace<T>(
        &self,
        pair: &RegionCarrierPair,
        count: usize,
    ) -> ExactCurveResult<Vec<T>> {
        self.require_pair_value(pair, storage::workspace(count))
    }

    /// A required step must complete before this pair can publish evidence.
    /// Keep the original operands on a refused allocation or interrupted proof.
    fn require_pair_value<T>(
        &self,
        pair: &RegionCarrierPair,
        value: Classification<T>,
    ) -> ExactCurveResult<T> {
        match crate::policy::classification_after_work(value) {
            Classification::Decided(values) => Ok(values),
            Classification::Uncertain(reason) => Err(self.blocked_pair(pair, reason)),
        }
    }

    /// Reserve the exact number of output slots before converting a
    /// complete kernel list or publishing one isolated witness. Only
    /// arrays and length-preserving iterators over kernel slices or vectors enter here.
    fn pair_values<T>(
        &self,
        pair: &RegionCarrierPair,
        values: impl IntoIterator<Item = T, IntoIter: ExactSizeIterator>,
    ) -> ExactCurveResult<Vec<T>> {
        let values = values.into_iter();
        if values.len() == 0 {
            return Ok(Vec::new());
        }
        let mut retained = self.pair_workspace(pair, values.len())?;
        retained.extend(values);
        Ok(retained)
    }

    /// Record non-isolated point images before incomplete replay. Both
    /// can occur together. A complete finite result needs no diagnostics.
    fn parallel_blockers(
        &self,
        pair: &RegionCarrierPair,
        point_image: bool,
        incomplete: bool,
    ) -> ExactCurveResult<Vec<RegionPairBlocker>> {
        let mut blockers =
            self.pair_workspace(pair, usize::from(point_image) + usize::from(incomplete))?;
        if point_image {
            blockers.push(RegionPairBlocker::PointImageParameterComponent);
        }
        if incomplete {
            blockers.push(RegionPairBlocker::IncompleteReplay);
        }
        Ok(blockers)
    }

    /// Share a chord overlap in arrangement order even if discovery started
    /// from the rational operand. Retain the original carrier families.
    fn chord_overlap(
        &self,
        pair: &RegionCarrierPair,
        source: BezierAlgebraicChordRationalOverlap2,
        chord_first: bool,
    ) -> ExactCurveResult<CurveOverlapCorrespondence2> {
        CurveOverlapCorrespondence2::chord_rational(
            source,
            chord_first,
            CurveOperation2::Boolean,
            [
                self.data.carriers[pair.first_carrier_index].family,
                self.data.carriers[pair.second_carrier_index].family,
            ],
        )
    }

    /// Keep a geometric decline available for analytic fallback or reporting.
    /// Neither an exhausted proof nor a refused diagnostic slot is a geometric
    /// decline. Both stop discovery with the original operand families.
    fn uncertain_pair(
        &self,
        pair: &RegionCarrierPair,
        reason: UncertaintyReason,
    ) -> ExactCurveResult<RegionPairResult> {
        self.pair_classification::<()>(pair, Classification::Uncertain(reason))?;
        Ok(RegionPairResult {
            blockers: self.pair_values(pair, [RegionPairBlocker::Uncertain(reason)])?,
            ..RegionPairResult::empty()
        })
    }

    /// Try the retained line image of a rational parallel over its exact finite trim.
    /// Reserve one slot per native contact and map each local parameter back to that trim.
    /// A refused list stops discovery before an alternative kernel can run.
    /// Overlaps, incomplete images and undecided geometry pass to general discovery.
    pub(super) fn affine_parallel_native_pair_result(
        &self,
        pair: &RegionCarrierPair,
        parallel: &BezierParallel2,
        parallel_index: usize,
        curve: &BezierSubcurve2,
        parallel_is_first: bool,
        range: &CurveParameterRange2,
    ) -> ExactCurveResult<Option<RegionPairResult>> {
        // Declining a specialization must not discard reached shared limits.
        let decline = || {
            if hypersolve::work_budget::exhaustion().is_some() {
                Err(self.blocked_pair(pair, UncertaintyReason::BudgetExhausted))
            } else {
                Ok(None)
            }
        };
        let crate::BezierParallelSource2::Rational(source) = parallel.source() else {
            return decline();
        };
        let Some(source) = source.retained_exact_line_image() else {
            return decline();
        };
        let strict = self.data.policy.strict_counterpart();
        let curve_index = if parallel_is_first {
            pair.second_carrier_index
        } else {
            pair.first_carrier_index
        };
        let geometry = crate::bezier_region::materialized_native_subcurve_segment(curve, &strict)
            .map_err(|cause| self.invalid(curve_index, cause))?;
        if self.optional_pair_decision(pair, geometry)?.is_none() {
            return decline();
        }
        let contains = CurveParameterDomain2::new(&CurveParameterRange2::unit(), None)
            .contains_finite_range(range, &strict)
            .map_err(|cause| self.invalid(parallel_index, cause))?;
        if self.optional_pair_decision(pair, contains)? != Some(true) {
            return decline();
        }
        let Some((start, end)) = range.scalar_endpoints() else {
            return decline();
        };
        if crate::classify::compare_reals(start, end, &strict) != Some(Ordering::Less) {
            return decline();
        }
        let line = source
            .offset_left(parallel.distance().clone())
            .map_err(|cause| self.invalid(parallel_index, cause))?;
        let endpoints = self.authored_neighbor_endpoint_images(pair, parallel_index)?;
        let endpoint = |parameter: &CurveParameter2, scalar: &Real| {
            endpoints
                .iter()
                .find(|(known, _)| known == parameter)
                .map_or_else(
                    || line.point_at(scalar.clone()),
                    |(_, point)| Ok(point.clone()),
                )
                .map_err(|cause| self.invalid(parallel_index, cause))
        };
        // The original line is injective and start < end is certified above.
        // Restriction preserves its support direction and offset provenance.
        let line = line
            .fragment_between_with_certified_direction(
                endpoint(range.start(), start)?,
                endpoint(range.end(), end)?,
                false,
            )
            .map_err(|cause| self.invalid(parallel_index, cause))?;
        let line_curve =
            Curve2::try_from(line).map_err(|cause| self.invalid(parallel_index, cause))?;
        let other_curve =
            Curve2::try_from(curve.clone()).map_err(|cause| self.invalid(curve_index, cause))?;
        let (first, second) = if parallel_is_first {
            (&line_curve, &other_curve)
        } else {
            (&other_curve, &line_curve)
        };
        let Some(native) =
            optional_exact_proof(CurveIntersectionContext::try_new(first, second, &strict))?
        else {
            return decline();
        };
        let Some(native) = optional_exact_proof(native.result_view())? else {
            return decline();
        };
        if !native.is_complete()
            || !native.overlaps().is_empty()
            || !native.parameter_components().is_empty()
        {
            return decline();
        }
        let mut contacts = self.pair_workspace(pair, native.contacts().len())?;
        for contact in native.contacts() {
            let local = if parallel_is_first {
                contact.first().local_parameter()
            } else {
                contact.second().local_parameter()
            };
            let mapped = if local.scalar() == Some(&Real::zero()) {
                range.start().clone()
            } else if local.scalar() == Some(&Real::one()) {
                range.end().clone()
            } else {
                let Some(local) = local.as_bezier_parameter() else {
                    return decline();
                };
                let image = local
                    .affine_image_unbounded(&(end - start), start, &strict)
                    .map_err(|cause| self.invalid(parallel_index, cause))?;
                let Some(mapped) = self.optional_pair_decision(pair, image)? else {
                    return decline();
                };
                CurveParameter2::from(mapped)
            };
            let mut evidence = RegionPairContactEvidence::from_intersection(contact);
            if parallel_is_first {
                evidence.first_parameter = mapped;
            } else {
                evidence.second_parameter = mapped;
            }
            contacts.push(evidence);
        }
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(self.blocked_pair(pair, UncertaintyReason::BudgetExhausted));
        }
        Ok(Some(RegionPairResult {
            contacts,
            overlaps: Vec::new(),
            blockers: Vec::new(),
        }))
    }

    /// Select only witnesses for this parallel, in construction order.
    /// Keep their line endpoints available to recover certified contacts.
    fn parallel_line_tangencies<'b>(
        &self,
        pair: &RegionCarrierPair,
        parallel: &BezierParallel2,
        contacts: &'b [crate::bezier::BezierParallelLineTangentContact2],
    ) -> ExactCurveResult<Vec<&'b crate::bezier::BezierParallelLineTangentContact2>> {
        let mut matching = self.pair_workspace(pair, contacts.len())?;
        matching.extend(
            contacts
                .iter()
                .filter(|contact| contact.parallel() == parallel),
        );
        Ok(matching)
    }

    /// Supply the supporting-line solver with the retained tangency roots.
    /// Include a tangent loop seam once, even if it already has a witness.
    /// Reserve room for the possible seam before copying parameters.
    fn parallel_tangent_parameters(
        &self,
        pair: &RegionCarrierPair,
        contacts: &[&crate::bezier::BezierParallelLineTangentContact2],
        authored: Option<&(Real, RealSign)>,
    ) -> ExactCurveResult<Vec<Real>> {
        let seam = authored.filter(|(_, sign)| *sign == RealSign::Zero);
        let mut parameters =
            self.pair_workspace(pair, contacts.len() + usize::from(seam.is_some()))?;
        parameters.extend(contacts.iter().map(|contact| contact.parameter().clone()));
        if let Some((parameter, _)) = seam
            && !parameters.contains(parameter)
        {
            parameters.push(parameter.clone());
        }
        Ok(parameters)
    }

    /// Intersect the parallel with a retained line. On a regular circular piece try native
    /// incidence first, then clip its contacts in the source domain. A geometric decline
    /// leaves the supporting-line kernel responsible for the contact classification.
    pub(super) fn parallel_line_pair_result(
        &self,
        pair: &RegionCarrierPair,
        parallel: &BezierParallel2,
        parallel_index: usize,
        curve: &BezierSubcurve2,
        parallel_is_first: bool,
        regular_range: Option<&CurveParameterRange2>,
    ) -> ExactCurveResult<Classification<Option<RegionPairResult>>> {
        let line_index = if parallel_is_first {
            pair.second_carrier_index
        } else {
            pair.first_carrier_index
        };
        let retained = BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: curve.clone(),
        };
        let line = match crate::bezier_region::retained_line_fragment_segment(
            &retained,
            &self.data.policy,
        )
        .map_err(|cause| self.invalid(line_index, cause))?
        {
            Classification::Decided(line) => line,
            Classification::Uncertain(UncertaintyReason::Unsupported) => {
                return Ok(Classification::Decided(None));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let strict = self.data.policy.strict_counterpart();
        let native_line = matches!(curve, BezierSubcurve2::Quadratic(curve) if curve.retained_exact_line_image().is_some());
        let component = match (native_line, regular_range) {
            (true, Some(range)) => match crate::policy::optional_specialization(
                parallel
                    .retained_circular_component_on_range(range, &strict)
                    .map_err(|cause| self.invalid(parallel_index, cause))?,
            ) {
                Classification::Decided(component) => component,
                Classification::Uncertain(reason) => return Err(self.blocked_pair(pair, reason)),
            },
            _ => None,
        };
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(self.blocked_pair(pair, UncertaintyReason::BudgetExhausted));
        }
        if native_line
            && let Some(range) = regular_range
            && let Some((component, _)) = component
        {
            let line_curve = crate::Curve2::try_from(line.clone())
                .map_err(|cause| self.invalid(line_index, cause))?;
            let component_curve = crate::Curve2::try_from(component)
                .map_err(|cause| self.invalid(parallel_index, cause))?;
            let (first, second) = if parallel_is_first {
                (&component_curve, &line_curve)
            } else {
                (&line_curve, &component_curve)
            };
            let native = (|| -> ExactCurveResult<Option<RegionPairResult>> {
                let context = CurveIntersectionContext::try_new(first, second, &strict)?;
                let result = context.result_view()?;
                if result.is_complete()
                    && result.overlaps().is_empty()
                    && result.parameter_components().is_empty()
                {
                    let domain = CurveParameterDomain2::new(range, None);
                    let mut contacts = self.pair_workspace(pair, result.contacts().len())?;
                    let mut complete = true;
                    let shared_line_parameter = self
                        .authored_carrier_shared_endpoints(
                            pair.first_carrier_index,
                            pair.second_carrier_index,
                        )
                        .map(|(first_start, second_start)| {
                            let at_start = if parallel_is_first {
                                second_start
                            } else {
                                first_start
                            };
                            let carrier = &self.data.carriers[line_index];
                            if at_start {
                                carrier_traversal_start(carrier)
                            } else {
                                carrier_traversal_end(carrier)
                            }
                        });
                    for contact in result.contacts() {
                        let line_parameter = if parallel_is_first {
                            contact.second().local_parameter()
                        } else {
                            contact.first().local_parameter()
                        };
                        if shared_line_parameter
                            .is_some_and(|parameter| parameter == line_parameter)
                        {
                            continue;
                        }
                        let mut evidence = RegionPairContactEvidence::from_intersection(contact);
                        if let Some(point) = contact.point().coordinates()
                            && let Some(parameter) = self.authored_neighbor_parameter_at_point(
                                pair,
                                parallel_index,
                                point,
                            )?
                        {
                            if parallel_is_first {
                                evidence.first_parameter = parameter;
                            } else {
                                evidence.second_parameter = parameter;
                            }
                        }
                        let parameter = if parallel_is_first {
                            evidence.first_parameter()
                        } else {
                            evidence.second_parameter()
                        };
                        let contains = domain
                            .contains_finite_parameter(parameter, &strict)
                            .map_err(|cause| self.invalid(parallel_index, cause))?;
                        match self.optional_pair_decision(pair, contains)? {
                            Some(true) => contacts.push(evidence),
                            Some(false) => {}
                            None => {
                                complete = false;
                                break;
                            }
                        }
                    }
                    if complete {
                        return Ok(Some(RegionPairResult {
                            contacts,
                            overlaps: Vec::new(),
                            blockers: Vec::new(),
                        }));
                    }
                }
                Ok(None)
            })();
            if hypersolve::work_budget::exhaustion().is_some() {
                return Err(self.blocked_pair(pair, UncertaintyReason::BudgetExhausted));
            }
            if let Some(result) = optional_exact_proof(native)?.flatten() {
                return Ok(Classification::Decided(Some(result)));
            }
        }
        let certified_tangent_contacts = self.parallel_line_tangencies(
            pair,
            parallel,
            match curve {
                BezierSubcurve2::Quadratic(curve) => {
                    curve.retained_parallel_line_tangent_contacts()
                }
                BezierSubcurve2::Cubic(_)
                | BezierSubcurve2::RationalQuadratic(_)
                | BezierSubcurve2::Rational(_) => &[],
            },
        )?;
        // The loop topology already owns its shared adjacent endpoint. Feed
        // that authored root and its exact first-order kind to the univariate
        // support kernel, which can divide it before isolating every residual
        // contact. This avoids asking independently materialized endpoint
        // expressions to rediscover their equality while preserving complete
        // detection of any later crossing of the finite line segment.
        let (direction_x, direction_y) = line.delta();
        let authored_contact = self.authored_parallel_support_contact(
            pair,
            parallel,
            parallel_index,
            &direction_x,
            &direction_y,
            regular_range,
        )?;
        let certified_crossing = authored_contact.as_ref().and_then(|(parameter, cross)| {
            let direction = match cross {
                RealSign::Positive => BezierLineCrossingDirection::NegativeToPositive,
                RealSign::Negative => BezierLineCrossingDirection::PositiveToNegative,
                RealSign::Zero => return None,
            };
            Some((parameter, direction))
        });
        let certified_tangent_parameters = self.parallel_tangent_parameters(
            pair,
            &certified_tangent_contacts,
            authored_contact.as_ref(),
        )?;
        let relation = match match regular_range {
            Some(range) => parallel
                .relation_to_supporting_line_on_regular_range_with_certified_contacts(
                    &line,
                    range,
                    certified_crossing,
                    &certified_tangent_parameters,
                    false,
                    &self.data.policy,
                ),
            None => parallel.relation_to_supporting_line_with_direction_and_certified_contacts(
                &line,
                &direction_x,
                &direction_y,
                certified_crossing,
                &certified_tangent_parameters,
                false,
                &self.data.policy,
            ),
        }
        .map_err(|cause| self.invalid(parallel_index, cause))?
        {
            Classification::Decided(relation) => relation,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let contacts = match relation {
            BezierLineContactRelation::ControlHullDisjoint { .. }
            | BezierLineContactRelation::NoContact => {
                return Ok(Classification::Decided(Some(RegionPairResult {
                    contacts: Vec::new(),
                    overlaps: Vec::new(),
                    blockers: Vec::new(),
                })));
            }
            BezierLineContactRelation::OnSupportingLine => {
                return Ok(Classification::Decided(None));
            }
            BezierLineContactRelation::Contacts { contacts } => contacts,
        };
        let reversed_line = LineSeg2::try_new(line.end().clone(), line.start().clone())
            .map_err(|cause| self.invalid(line_index, cause))?;
        let mut retained_parameters = self.pair_workspace(pair, contacts.len())?;
        let mut retained_certified_tangencies = Vec::new();
        for contact in contacts {
            if contact.parameter().scalar().is_some_and(|parameter| {
                authored_contact
                    .as_ref()
                    .is_some_and(|(authored, _)| parameter == authored)
            }) {
                continue;
            }
            if let Some(certified) = contact.parameter().scalar().and_then(|parameter| {
                certified_tangent_contacts
                    .iter()
                    .find(|certified| certified.parameter() == parameter)
            }) {
                self.require_pair_value(
                    pair,
                    storage::push(&mut retained_certified_tangencies, *certified),
                )?;
                continue;
            }
            let from_start = match match regular_range {
                Some(range) => parallel.supporting_line_parameter_order_on_regular_range(
                    contact.parameter(),
                    &line,
                    range,
                    &self.data.policy,
                ),
                None => parallel.supporting_line_parameter_order(
                    contact.parameter(),
                    &line,
                    &self.data.policy,
                ),
            }
            .map_err(|cause| self.invalid(parallel_index, cause))?
            {
                Classification::Decided(order) => order,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let from_end = match match regular_range {
                Some(range) => parallel.supporting_line_parameter_order_on_regular_range(
                    contact.parameter(),
                    &reversed_line,
                    range,
                    &self.data.policy,
                ),
                None => parallel.supporting_line_parameter_order(
                    contact.parameter(),
                    &reversed_line,
                    &self.data.policy,
                ),
            }
            .map_err(|cause| self.invalid(parallel_index, cause))?
            {
                Classification::Decided(order) => order,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            if from_start == Ordering::Less || from_end == Ordering::Less {
                continue;
            }
            retained_parameters.push(contact.parameter().clone());
        }
        let replay = self.parallel_exact_parameter_pair_result(
            parallel,
            curve,
            retained_parameters,
            parallel_is_first,
        );
        let mut result = match replay.map_err(|cause| self.invalid(parallel_index, cause))? {
            Classification::Decided(Some(result)) => result,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        self.require_pair_value(
            pair,
            storage::reserve_for_append(&mut result.contacts, retained_certified_tangencies.len()),
        )?;
        for certified in retained_certified_tangencies {
            let (line_parameter, point) = match certified.line_endpoint() {
                BezierEndpoint::Start => (Real::zero(), line.start().clone()),
                BezierEndpoint::End => (Real::one(), line.end().clone()),
            };
            let parallel_parameter = BezierParameter2::Exact(certified.parameter().clone());
            let line_parameter = BezierParameter2::Exact(line_parameter);
            let (first_parameter, second_parameter) = if parallel_is_first {
                (parallel_parameter, line_parameter)
            } else {
                (line_parameter, parallel_parameter)
            };
            result
                .contacts
                .push(RegionPairContactEvidence::direct_bezier(
                    first_parameter,
                    second_parameter,
                    Some(CurvePoint2::from(point)),
                    false,
                    None,
                ));
        }
        Ok(Classification::Decided(Some(result)))
    }

    /// Intersect the retained parallel range with the supporting circle of a native arc.
    /// Reuse certified tangent multiplicities, then restrict the candidates to the arc's
    /// sweep or invert its rational conic chart. A missing chart or parameter can decline
    /// this path. A decided empty contact list excludes every candidate on the arc.
    /// Preserve resource refusals on either channel for the owning pair to report.
    pub(super) fn parallel_arc_pair_result(
        &self,
        parallel: &BezierParallel2,
        range: &CurveParameterRange2,
        curve: &BezierSubcurve2,
        parallel_is_first: bool,
    ) -> CurveResult<Classification<Option<RegionPairResult>>> {
        let segment = match crate::bezier_region::materialized_native_subcurve_segment(
            curve,
            &self.data.policy,
        )? {
            Classification::Decided(segment) => segment,
            Classification::Uncertain(UncertaintyReason::Unsupported) => {
                return Ok(Classification::Decided(None));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let Segment2::Arc(arc) = segment else {
            return Ok(Classification::Decided(None));
        };
        let circle = match curve {
            BezierSubcurve2::RationalQuadratic(curve) => curve.retained_circular_conic(),
            BezierSubcurve2::Rational(curve) => curve.retained_circular_conic(),
            BezierSubcurve2::Quadratic(_) | BezierSubcurve2::Cubic(_) => None,
        };
        let certified_tangent_contacts = match circle {
            Some(circle) => decided!(
                circle.parallel_tangent_contacts_for(parallel, &self.data.policy),
                Ok
            ),
            None => Vec::new(),
        };
        let certified_tangent_parameters = decided!(
            crate::rational_bezier::RationalQuadraticParallelCircleContact2::deflation_roots(
                &certified_tangent_contacts
            ),
            Ok
        );
        let incidence = decided!(
            parallel.circle_incidence_with_point_evidence(
                arc.center(),
                arc.radius_squared_ref(),
                range,
                &certified_tangent_parameters,
                &self.data.policy,
            )?,
            Ok
        );
        let mut parameters = decided!(crate::storage::workspace(incidence.len()), Ok);
        let in_sweep = |point: &crate::Point2| {
            crate::policy::optional_predicate(self.data.policy.bounded_exact_predicate_pass(|| {
                arc.contains_sweep_point_with_policy(point, &self.data.policy)
            }))
        };
        for incidence in incidence {
            let parameter = &incidence.parameter;
            if let Some(contact) = parameter.scalar().and_then(|parameter| {
                certified_tangent_contacts
                    .iter()
                    .find(|contact| contact.parameter == *parameter)
            }) && decided!(in_sweep(&contact.point), Ok) == Some(false)
            {
                // Circle incidence is already certified. A finite-sweep
                // exclusion needs neither another radius proof nor a conic
                // inverse at its possible affine infinity.
                continue;
            }
            parameters.push(incidence);
        }
        // The incidence result already owns radial crossing evidence, including
        // tangency. Use the same conic inverse for represented and selected
        // parameters instead of rebuilding scalar point/tangent intersections.
        let rational = RationalBezier2::try_from_subcurve(curve)?;
        let controls = rational.quadratic_homogeneous_controls(&self.data.policy)?;
        if decided!(crate::policy::optional_specialization(controls), Ok).is_some() {
            let mut contacts = decided!(crate::storage::workspace(parameters.len()), Ok);
            for incidence in &parameters {
                let parallel_parameter = &incidence.parameter;
                let radial_crossing_sign = incidence.radial_crossing_sign;
                let certified_contact = parallel_parameter.scalar().and_then(|parameter| {
                    certified_tangent_contacts
                        .iter()
                        .find(|contact| contact.parameter == *parameter)
                });
                let certified_point = incidence
                    .point
                    .as_ref()
                    .or_else(|| certified_contact.map(|contact| &contact.point));
                if certified_point.is_none()
                    && let Some(exact) = parallel_parameter.scalar()
                {
                    let point = parallel.point_at_with_policy(exact, &self.data.policy)?;
                    // A finite-arc rejection is optional. Unresolved scalar
                    // coordinates retain the selected point's exact field.
                    if let Some(point) = decided!(crate::policy::optional_predicate(point), Ok)
                        && decided!(in_sweep(&point), Ok) == Some(false)
                    {
                        continue;
                    }
                }
                let point = certified_point.map_or_else(
                    || {
                        CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new(
                            parallel.clone(),
                            parallel_parameter.clone(),
                            &self.data.policy,
                        ))
                    },
                    |point| CurvePoint2::from(point.clone()),
                );
                let other_parameter = if let Some(point) = certified_point
                    && *point == *rational.start()
                {
                    CurveParameter2::from(Real::zero())
                } else if let Some(point) = certified_point
                    && *point == *rational.end()
                {
                    CurveParameter2::from(Real::one())
                } else {
                    // Circle incidence already proves that this point lies on
                    // the conic. Its homogeneous inverse stays in the retained
                    // point field and decides the original closed unit chart;
                    // no independent image polynomial is needed for the cut.
                    let inverse =
                        crate::bezier_offset::quadratic_conic_parameter_at_incident_point(
                            &point,
                            &rational,
                            &self.data.policy,
                        )?;
                    match decided!(crate::policy::optional_predicate(inverse), Ok) {
                        Some(Some(parameter)) => parameter,
                        Some(None) => continue,
                        None => return Ok(Classification::Decided(None)),
                    }
                };
                let parallel_parameter = CurveParameter2::from(parallel_parameter.clone());
                let (first_parameter, second_parameter) = if parallel_is_first {
                    (parallel_parameter, other_parameter)
                } else {
                    (other_parameter, parallel_parameter)
                };
                let tangent_cross_sign = radial_crossing_sign.map(|sign| {
                    if arc.is_clockwise() ^ !parallel_is_first {
                        match sign {
                            RealSign::Positive => RealSign::Negative,
                            RealSign::Negative => RealSign::Positive,
                            RealSign::Zero => RealSign::Zero,
                        }
                    } else {
                        sign
                    }
                });
                contacts.push(RegionPairContactEvidence::direct(
                    first_parameter,
                    second_parameter,
                    Some(point),
                    matches!(
                        tangent_cross_sign,
                        Some(RealSign::Positive | RealSign::Negative)
                    ),
                    tangent_cross_sign,
                ));
            }
            return Ok(Classification::Decided(Some(RegionPairResult {
                contacts,
                overlaps: Vec::new(),
                blockers: Vec::new(),
            })));
        }
        let mut retained_parameters = decided!(crate::storage::workspace(parameters.len()), Ok);
        for incidence in parameters {
            let parameter = incidence.parameter;
            if let Some(contact) = parameter.scalar().and_then(|parameter| {
                certified_tangent_contacts
                    .iter()
                    .find(|contact| contact.parameter == *parameter)
            }) {
                match arc.contains_point_with_policy(&contact.point, &self.data.policy) {
                    Classification::Decided(true) => retained_parameters.push(parameter),
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                continue;
            }
            let Some(exact) = parameter.scalar() else {
                return Ok(Classification::Decided(None));
            };
            let point = decided!(parallel.point_at_with_policy(exact, &self.data.policy)?, Ok);
            match arc.contains_point_with_policy(&point, &self.data.policy) {
                Classification::Decided(true) => retained_parameters.push(parameter),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        self.parallel_exact_parameter_pair_result(
            parallel,
            curve,
            retained_parameters,
            parallel_is_first,
        )
    }

    /// Replay a finite list of parallel parameters against the rational span's unit chart.
    /// Each parameter must yield a scalar point and finitely many scalar preimages.
    /// A strict derivative cross sign certifies transverse orientation in operand order.
    /// Zero or unresolved cross signs leave that hint absent.
    pub(super) fn parallel_exact_parameter_pair_result(
        &self,
        parallel: &BezierParallel2,
        curve: &BezierSubcurve2,
        parallel_parameters: Vec<BezierParameter2>,
        parallel_is_first: bool,
    ) -> CurveResult<Classification<Option<RegionPairResult>>> {
        let rational = RationalBezier2::try_from_subcurve(curve)?;
        let mut result_contacts =
            decided!(crate::storage::workspace(parallel_parameters.len()), Ok);
        for parallel_parameter in parallel_parameters {
            let Some(parallel_parameter_exact) = parallel_parameter.scalar() else {
                return Ok(Classification::Decided(None));
            };
            let point = decided!(
                parallel.point_at_with_policy(parallel_parameter_exact, &self.data.policy)?,
                Ok
            );
            let other_parameters = match rational.point_incidence_on_range(
                &point,
                &crate::CurveParameterRange2::unit(),
                &self.data.policy,
            )? {
                Classification::Decided(RationalBezierPointIncidence2::Parameters(parameters)) => {
                    parameters
                }
                Classification::Decided(RationalBezierPointIncidence2::EntireCurve) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let parallel_derivative = decided!(
                parallel.derivative_at_with_policy(parallel_parameter_exact, &self.data.policy)?,
                Ok
            );
            for other_parameter in other_parameters {
                let Some(other_parameter_exact) = other_parameter.scalar() else {
                    return Ok(Classification::Decided(None));
                };
                let other_derivative = decided!(
                    rational.derivative_at_classified(other_parameter_exact, &self.data.policy),
                    Ok
                );
                let cross = parallel_derivative.dx() * other_derivative.dy()
                    - parallel_derivative.dy() * other_derivative.dx();
                // This is an optional transverse hint. An unresolved exact
                // zero already means no hint; consuming an approximate zero
                // would unnecessarily weaken all later retained contacts.
                let parallel_cross_other = self
                    .data
                    .policy
                    .bounded_exact_predicate_pass(|| real_sign(&cross, &self.data.policy));
                let tangent_cross_sign = parallel_cross_other.and_then(|sign| match sign {
                    RealSign::Positive | RealSign::Negative => Some(if parallel_is_first {
                        sign
                    } else {
                        match sign {
                            RealSign::Positive => RealSign::Negative,
                            RealSign::Negative => RealSign::Positive,
                            RealSign::Zero => unreachable!(),
                        }
                    }),
                    RealSign::Zero => None,
                });
                let (first_parameter, second_parameter) = if parallel_is_first {
                    (parallel_parameter.clone(), other_parameter)
                } else {
                    (other_parameter, parallel_parameter.clone())
                };
                decided!(
                    crate::storage::push(
                        &mut result_contacts,
                        RegionPairContactEvidence::direct_bezier(
                            first_parameter,
                            second_parameter,
                            Some(CurvePoint2::from(point.clone())),
                            tangent_cross_sign.is_some(),
                            tangent_cross_sign,
                        )
                    ),
                    Ok
                );
            }
        }
        Ok(Classification::Decided(Some(RegionPairResult {
            contacts: result_contacts,
            overlaps: Vec::new(),
            blockers: Vec::new(),
        })))
    }

    /// Whether the two fragments meet in traversal order in the same authored loop,
    /// including the last fragment followed by the first.
    pub(super) fn authored_carriers_are_adjacent(&self, pair: &RegionCarrierPair) -> bool {
        self.authored_carrier_shared_endpoints(pair.first_carrier_index, pair.second_carrier_index)
            .is_some()
    }

    /// Returns the authored endpoint shared by each carrier. `true` names its
    /// traversal start and `false` its traversal end. When a two-fragment loop
    /// meets in both directions, return the first fragment's traversal end.
    pub(super) fn authored_carrier_shared_endpoints(
        &self,
        first: usize,
        second: usize,
    ) -> Option<(bool, bool)> {
        let first = &self.data.carriers[first];
        let second = &self.data.carriers[second];
        if first.operand != second.operand || first.loop_index != second.loop_index {
            return None;
        }
        let region = match first.operand {
            CurveRegionBooleanOperand2::First => self.data.first,
            CurveRegionBooleanOperand2::Second => self.data.second,
        };
        let fragment_count = region
            .boundary_loops()
            .get(first.loop_index)
            .map(|boundary| boundary.fragments().len())?;
        let first_precedes_second = first.fragment_index.checked_add(1)
            == Some(second.fragment_index)
            || (second.fragment_index == 0
                && first.fragment_index.checked_add(1) == Some(fragment_count));
        let second_precedes_first = second.fragment_index.checked_add(1)
            == Some(first.fragment_index)
            || (first.fragment_index == 0
                && second.fragment_index.checked_add(1) == Some(fragment_count));
        if first_precedes_second {
            Some((false, true))
        } else if second_precedes_first {
            Some((true, false))
        } else {
            None
        }
    }

    /// Certifies a circle/chord pair across operands from a shared support.
    ///
    /// A line tangent at the authored neighbor's endpoint cannot meet
    /// the circle elsewhere. Transfer that fact to another chord on the
    /// same line, then clip the endpoint to its finite range. A proof
    /// confined to the neighbor segment cannot exclude a second crossing.
    fn cross_operand_tangent_support_contact(
        &self,
        pair: &RegionCarrierPair,
        cusp: &crate::BezierAlgebraicCuspSemicircleFragment2,
        cusp_index: usize,
        chord: &crate::BezierAlgebraicChord2,
        chord_index: usize,
        cusp_is_first: bool,
    ) -> ExactCurveResult<Option<RegionPairResult>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(self.blocked_pair(pair, UncertaintyReason::BudgetExhausted));
        }
        let cusp_carrier = &self.data.carriers[cusp_index];
        if cusp_carrier.operand == self.data.carriers[chord_index].operand {
            return Ok(None);
        }
        for (sibling_index, sibling) in self.data.carriers.iter().enumerate() {
            let CurveSupport2::Line(sibling_chord) = &sibling.geometry else {
                continue;
            };
            if sibling.operand != cusp_carrier.operand
                || sibling.loop_index != cusp_carrier.loop_index
                || !sibling_chord.shares_retained_support(chord)
            {
                continue;
            }
            let Some((cusp_at_start, sibling_at_start)) =
                self.authored_carrier_shared_endpoints(cusp_index, sibling_index)
            else {
                continue;
            };
            let support_meets_only_at_endpoint = self.optional_carrier_predicate(
                pair,
                sibling_index,
                cusp.retained_authored_chord_tangency(
                    sibling_chord,
                    cusp_at_start,
                    &self.data.policy,
                ),
            )? == Some(true)
                || self.optional_carrier_predicate(
                    pair,
                    sibling_index,
                    self.data.policy.strict_predicate_pass(|| {
                        cusp.certified_adjacent_chord_tangency(
                            sibling_chord,
                            cusp_at_start,
                            &self.data.policy,
                        )
                    }),
                )? == Some(true);
            if !support_meets_only_at_endpoint {
                continue;
            }
            let point = if sibling_at_start {
                sibling_chord.start().clone()
            } else {
                sibling_chord.end().clone()
            };
            let Some(chord_parameter) = self.optional_carrier_predicate(
                pair,
                chord_index,
                chord.parameter_at_certified_point(point.clone(), &self.data.policy),
            )?
            else {
                continue;
            };
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-circle-chord-pair",
                "cross-operand-tangent-support",
            );
            let Some(chord_parameter) = chord_parameter else {
                return Ok(Some(RegionPairResult::empty()));
            };
            return self
                .retained_cusp_chord_pair_result(
                    cusp,
                    chord,
                    pair,
                    cusp_is_first,
                    std::iter::once(BezierAlgebraicCuspSemicircleRetainedChordContact2 {
                        cusp_parameter: cusp.endpoint_parameter(cusp_at_start).clone(),
                        chord_parameter,
                        point,
                        tangent_cross_sign: RealSign::Zero,
                    }),
                )
                .map(Some);
        }
        Ok(None)
    }

    /// Find a chart of the same supporting circle adjacent to the other fragment
    /// in its authored loop. Return the chart index and both traversal endpoint
    /// flags if qualifying charts agree on the other fragment's endpoint.
    /// Callers check which part of the circle belongs to the requested chart.
    pub(super) fn authored_supporting_circle_endpoint(
        &self,
        cusp_index: usize,
        other_index: usize,
        qualifies: impl Fn(&crate::BezierAlgebraicCuspSemicircleFragment2, bool) -> bool,
    ) -> Option<(usize, bool, bool)> {
        let cusp = match &self.data.carriers.get(cusp_index)?.geometry {
            CurveSupport2::Circle(cusp) => cusp,
            _ => return None,
        };
        let other_carrier = self.data.carriers.get(other_index)?;
        let mut certified = None;
        for (candidate_index, candidate) in self.data.carriers.iter().enumerate() {
            let CurveSupport2::Circle(candidate_cusp) = &candidate.geometry else {
                continue;
            };
            if candidate.operand != other_carrier.operand
                || candidate.loop_index != other_carrier.loop_index
                || !cusp
                    .semicircle()
                    .shares_structural_supporting_circle(candidate_cusp.semicircle())
            {
                continue;
            }
            let Some((candidate_at_start, other_at_start)) =
                self.authored_carrier_shared_endpoints(candidate_index, other_index)
            else {
                continue;
            };
            if !qualifies(candidate_cusp, candidate_at_start) {
                continue;
            }
            match certified {
                Some((_, _, previous)) if previous != other_at_start => return None,
                Some(_) => {}
                None => certified = Some((candidate_index, candidate_at_start, other_at_start)),
            }
        }
        certified
    }

    /// Test both endpoints against the constant coordinate of an axis support.
    /// One strict difference proves distinct lines. An undecided coordinate can
    /// leave the other endpoint usable, but a refusal stops the pair immediately.
    pub(super) fn axis_supports_differ(
        &self,
        pair: &RegionCarrierPair,
        axis_index: usize,
        axis_chord: &crate::BezierAlgebraicChord2,
        candidate: &crate::BezierAlgebraicChord2,
    ) -> ExactCurveResult<bool> {
        let Some(direction) = axis_chord.certified_axis_direction() else {
            return Ok(false);
        };
        let constant_axis = match direction.axis() {
            Axis2::X => Axis2::Y,
            Axis2::Y => Axis2::X,
        };
        for endpoint in [candidate.start(), candidate.end()] {
            let order = self.data.policy.strict_predicate_pass(|| {
                crate::BezierAlgebraicChord2::point_axis_order(
                    axis_chord.start(),
                    endpoint,
                    constant_axis,
                    &self.data.policy,
                )
            });
            if matches!(
                self.optional_carrier_predicate(pair, axis_index, order)?,
                Some(Ordering::Less | Ordering::Greater)
            ) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Compare the chord's retained support with an exact line under strict
    /// predicates. A proof of coincidence can route a parallel to the overlap
    /// kernel. Distinct supports settle an authored adjacent pair. A geometric
    /// decline proves neither, and a resource failure blocks both uses.
    pub(super) fn chord_line_noncollinearity(
        &self,
        pair: &RegionCarrierPair,
        chord: &crate::BezierAlgebraicChord2,
        line: &LineSeg2,
        line_index: usize,
    ) -> ExactCurveResult<Option<bool>> {
        self.optional_carrier_predicate(
            pair,
            line_index,
            self.data.policy.strict_predicate_pass(|| {
                chord.has_non_collinear_support_with_exact_line(line, &self.data.policy)
            }),
        )
    }

    /// Intersect represented line segments when the Bézier chart has an affine parameter.
    /// An authored adjacent pair already owns its isolated endpoint contact. A shared
    /// subsegment retains both parameter ranges, their relative traversal and the chord
    /// correspondence needed to trim it. Missing line representations decline
    /// the shortcut. Refused contact, overlap or diagnostic slots block the pair.
    pub(super) fn algebraic_chord_linear_bezier_pair_result(
        &self,
        pair: &RegionCarrierPair,
        chord: &crate::BezierAlgebraicChord2,
        chord_index: usize,
        curve: &BezierSubcurve2,
        curve_index: usize,
    ) -> ExactCurveResult<Option<RegionPairResult>> {
        let Some(chord_line) = chord.exact_line() else {
            return Ok(None);
        };
        let rational = RationalBezier2::try_from_subcurve(curve)
            .map_err(|cause| self.invalid(curve_index, cause))?;
        let Some(curve_line) = rational.exact_linear_parameterization_line() else {
            return Ok(None);
        };
        let relation = chord_line
            .intersect_line_with_policy(&curve_line, &self.data.policy)
            .map_err(|cause| self.invalid(chord_index, cause))?;
        let chord_parameter = |point: &crate::Point2| match chord
            .parameter_at_certified_point(CurvePoint2::from(point.clone()), &self.data.policy)
            .map_err(|cause| self.invalid(chord_index, cause))?
        {
            Classification::Decided(Some(parameter)) => Ok(Classification::Decided(
                CurveParameter2::from_algebraic_chord(parameter),
            )),
            Classification::Decided(None) => Err(self.invalid(
                chord_index,
                CurveError::Topology(
                    "an exact chord support contact was outside its finite chord".into(),
                ),
            )),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        };
        let chord_is_first = chord_index == pair.first_carrier_index;
        let result = match relation {
            crate::LineLineIntersection::None => RegionPairResult::empty(),
            crate::LineLineIntersection::Uncertain { reason } => {
                self.uncertain_pair(pair, reason)?
            }
            crate::LineLineIntersection::Point { point, b_param, .. } => {
                if self.authored_carriers_are_adjacent(pair) {
                    RegionPairResult::empty()
                } else {
                    let chord_parameter = match chord_parameter(&point)? {
                        Classification::Decided(parameter) => parameter,
                        Classification::Uncertain(reason) => {
                            return self.uncertain_pair(pair, reason).map(Some);
                        }
                    };
                    let curve_parameter = CurveParameter2::from(BezierParameter2::Exact(b_param));
                    let (chord_dx, chord_dy) = chord_line.delta();
                    let (curve_dx, curve_dy) = curve_line.delta();
                    let cross = Real::diff_of_products(&chord_dx, &curve_dy, &chord_dy, &curve_dx);
                    let Some(cross_sign) = real_sign(&cross, &self.data.policy) else {
                        return self
                            .uncertain_pair(pair, UncertaintyReason::RealSign)
                            .map(Some);
                    };
                    let cross_sign = orient_tangent_cross_sign(cross_sign, chord_is_first);
                    let (first_parameter, second_parameter) = if chord_is_first {
                        (chord_parameter, curve_parameter)
                    } else {
                        (curve_parameter, chord_parameter)
                    };
                    RegionPairResult {
                        contacts: self.pair_values(
                            pair,
                            [RegionPairContactEvidence::direct(
                                first_parameter,
                                second_parameter,
                                Some(CurvePoint2::from(point)),
                                cross_sign != RealSign::Zero,
                                Some(cross_sign),
                            )],
                        )?,
                        overlaps: Vec::new(),
                        blockers: Vec::new(),
                    }
                }
            }
            crate::LineLineIntersection::Overlap {
                segment, b_range, ..
            } => {
                let chord_start = match chord_parameter(segment.start())? {
                    Classification::Decided(parameter) => parameter,
                    Classification::Uncertain(reason) => {
                        return self.uncertain_pair(pair, reason).map(Some);
                    }
                };
                let chord_end = match chord_parameter(segment.end())? {
                    Classification::Decided(parameter) => parameter,
                    Classification::Uncertain(reason) => {
                        return self.uncertain_pair(pair, reason).map(Some);
                    }
                };
                let chord_range = CurveParameterRange2::new_validated(chord_start, chord_end);
                let (curve_start, curve_end, orientation) =
                    match compare_reals(b_range.start(), b_range.end(), &self.data.policy) {
                        Some(Ordering::Less) => (
                            b_range.start().clone(),
                            b_range.end().clone(),
                            CurveOverlapOrientation2::Same,
                        ),
                        Some(Ordering::Greater) => (
                            b_range.end().clone(),
                            b_range.start().clone(),
                            CurveOverlapOrientation2::Reversed,
                        ),
                        Some(Ordering::Equal) => {
                            return Err(self.invalid(
                                curve_index,
                                CurveError::Topology(
                                    "a positive-length exact line overlap had zero parameter range"
                                        .into(),
                                ),
                            ));
                        }
                        None => {
                            return self
                                .uncertain_pair(pair, UncertaintyReason::Ordering)
                                .map(Some);
                        }
                    };
                let curve_range = CurveParameterRange2::new_validated(
                    CurveParameter2::from(BezierParameter2::Exact(curve_start)),
                    CurveParameter2::from(BezierParameter2::Exact(curve_end)),
                );
                let correspondence = self.chord_overlap(
                    pair,
                    BezierAlgebraicChordRationalOverlap2::from_certified_ranges(
                        chord.clone(),
                        rational.clone(),
                        [chord_range.start(), chord_range.end()].map(|p| {
                            p.as_algebraic_chord()
                                .expect("certified chord range")
                                .clone()
                        }),
                        CurveParameterRange2::new_validated(
                            b_range.start().clone().into(),
                            b_range.end().clone().into(),
                        ),
                        orientation,
                    ),
                    chord_is_first,
                )?;
                let (first_range, second_range) = if chord_is_first {
                    (chord_range, curve_range)
                } else {
                    (curve_range, chord_range)
                };
                RegionPairResult {
                    contacts: Vec::new(),
                    overlaps: self.pair_values(
                        pair,
                        [CurveIntersectionOverlap2 {
                            first_span_index: 0,
                            second_span_index: 0,
                            endpoint_inclusion: [true, true],
                            first_range,
                            second_range,
                            orientation,
                            parameter_correspondence: correspondence,
                        }],
                    )?,
                    blockers: Vec::new(),
                }
            }
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-pair",
            "exact-linear-bezier",
        );
        Ok(Some(result))
    }

    /// Replays finite chord contacts through an authored adjacent Bezier whose
    /// image is shared with the other carrier.
    ///
    /// A retained chord endpoint and its adjacent boundary-carrier endpoint
    /// are already the same exact topology vertex.  Mapping that Bezier
    /// parameter through a certified rational-image overlap therefore gives
    /// an exact parameter for the chord endpoint on the other carrier without
    /// comparing independently adjoined point-coordinate fields.  The
    /// supporting-line kernel remains the completeness authority: this path
    /// succeeds only when its complete finite contact set matches those
    /// transported endpoints one-to-one. A geometric miss leaves the
    /// general kernel in charge. Refused work or storage ends discovery
    /// for this pair before any partial contact list can escape.
    pub(super) fn algebraic_chord_shared_image_endpoint_pair_result(
        &self,
        pair: &RegionCarrierPair,
        chord: &crate::BezierAlgebraicChord2,
        chord_index: usize,
        target: &RationalBezier2,
        target_index: usize,
    ) -> ExactCurveResult<Option<RegionPairResult>> {
        let chord_carrier = &self.data.carriers[chord_index];
        let target_carrier = &self.data.carriers[target_index];
        if chord_carrier.operand == target_carrier.operand {
            return Ok(None);
        }
        let region = match chord_carrier.operand {
            CurveRegionBooleanOperand2::First => self.data.first,
            CurveRegionBooleanOperand2::Second => self.data.second,
        };
        let Some(fragment_count) = region
            .boundary_loops()
            .get(chord_carrier.loop_index)
            .map(|boundary| boundary.fragments().len())
        else {
            return Ok(None);
        };
        if fragment_count < 2 {
            return Ok(None);
        }
        let predecessor_fragment = if chord_carrier.fragment_index == 0 {
            fragment_count - 1
        } else {
            chord_carrier.fragment_index - 1
        };
        let successor_fragment = (chord_carrier.fragment_index + 1) % fragment_count;
        let adjacent_carrier = |fragment_index| {
            self.data.carriers.iter().enumerate().find(|(_, carrier)| {
                carrier.operand == chord_carrier.operand
                    && carrier.loop_index == chord_carrier.loop_index
                    && carrier.fragment_index == fragment_index
            })
        };

        let in_target = |parameter: &CurveParameter2| {
            self.optional_carrier_predicate(
                pair,
                target_index,
                ExactCurveError::classify_result(parameter_in_carrier(
                    parameter,
                    target_carrier,
                    &self.data.policy,
                )),
            )
        };
        let mut mapped_endpoints = self.pair_workspace(pair, 2)?;
        for (fragment_index, source_parameter, chord_parameter, point) in [
            (
                predecessor_fragment,
                true,
                carrier_traversal_start(chord_carrier),
                chord.start(),
            ),
            (
                successor_fragment,
                false,
                carrier_traversal_end(chord_carrier),
                chord.end(),
            ),
        ] {
            let Some((source_index, source_carrier)) = adjacent_carrier(fragment_index) else {
                continue;
            };
            let CurveSupport2::Bezier(source_curve) = &source_carrier.geometry else {
                continue;
            };
            let source_parameter = if source_parameter {
                carrier_traversal_end(source_carrier)
            } else {
                carrier_traversal_start(source_carrier)
            };
            let Some(source_parameter) = source_parameter.as_bezier_parameter() else {
                continue;
            };
            let source = RationalBezier2::try_from_subcurve(source_curve)
                .map_err(|cause| self.invalid(source_index, cause))?;
            let Some(Some(target_parameter)) = self.optional_carrier_predicate(
                pair,
                source_index,
                RationalBezierOverlapParameterCorrespondence2::map_parameter_between_curves(
                    &source,
                    target,
                    source_parameter,
                    &self.data.policy,
                ),
            )?
            else {
                continue;
            };
            if in_target(&CurveParameter2::from(target_parameter.clone()))? == Some(true) {
                mapped_endpoints.push((target_parameter, chord_parameter.clone(), point.clone()));
            }
        }
        if mapped_endpoints.is_empty() {
            return Ok(None);
        }

        let Some(support_line) = self
            .optional_carrier_predicate(
                pair,
                chord_index,
                chord
                    .support_line(&self.data.policy)
                    .map(Classification::Decided),
            )?
            .flatten()
        else {
            return Ok(None);
        };
        let Some(BezierLineContactRelation::Contacts {
            contacts: line_contacts,
        }) = self.optional_pair_decision(
            pair,
            target.relation_to_line_with_contacts(&support_line, &self.data.policy),
        )?
        else {
            return Ok(None);
        };
        let mut finite_contacts = self.pair_workspace(pair, line_contacts.len())?;
        for contact in line_contacts {
            let parameter = CurveParameter2::from(contact.parameter().clone());
            match in_target(&parameter)? {
                Some(true) => finite_contacts.push(contact),
                Some(false) => {}
                None => return Ok(None),
            }
        }
        if finite_contacts.len() != mapped_endpoints.len() {
            return Ok(None);
        }

        let chord_is_first = chord_index == pair.first_carrier_index;
        // Each neighboring fragment contributes at most one endpoint.
        let matched = &mut [false; 2][..mapped_endpoints.len()];
        let mut contacts = self.pair_workspace(pair, finite_contacts.len())?;
        let mut tangent_sign = target.line_contact_tangent_signs(&support_line, &self.data.policy);
        for contact in finite_contacts {
            let mut match_index = None;
            for (index, (parameter, _, _)) in mapped_endpoints.iter().enumerate() {
                if matched[index] {
                    continue;
                }
                match self.optional_carrier_predicate(
                    pair,
                    target_index,
                    parameter.same_value(contact.parameter(), &self.data.policy),
                )? {
                    Some(true) if match_index.is_none() => match_index = Some(index),
                    Some(true) | None => return Ok(None),
                    Some(false) => {}
                }
            }
            let Some(match_index) = match_index else {
                return Ok(None);
            };
            matched[match_index] = true;
            let (_, chord_parameter, point) = &mapped_endpoints[match_index];
            let Some(chord_cross_target) =
                self.optional_carrier_predicate(pair, target_index, tangent_sign(&contact))?
            else {
                return Ok(None);
            };
            let tangent_cross_sign = orient_tangent_cross_sign(chord_cross_target, chord_is_first);
            let target_parameter = CurveParameter2::from(contact.parameter().clone());
            let (first_parameter, second_parameter) = if chord_is_first {
                (chord_parameter.clone(), target_parameter)
            } else {
                (target_parameter, chord_parameter.clone())
            };
            contacts.push(RegionPairContactEvidence::direct(
                first_parameter,
                second_parameter,
                Some(point.clone()),
                tangent_cross_sign != RealSign::Zero,
                Some(tangent_cross_sign),
            ));
        }
        if matched.iter().any(|matched| !matched) {
            return Ok(None);
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-pair",
            "shared-image-endpoints",
        );
        Ok(Some(RegionPairResult {
            contacts,
            overlaps: Vec::new(),
            blockers: Vec::new(),
        }))
    }

    /// Intersect a finite chord with a rational support, retaining any previously
    /// owned endpoint and its source parameter. A regular parallel component can
    /// supply its own line certificate. For an affine component, merge
    /// the unique isolated crossing proof into an already owned endpoint.
    /// A nonlinear component can have additional visits. Retain all of
    /// them before the owned endpoint. The caller clips unit-chart
    /// candidates on publication. A resource refusal blocks this pair.
    pub(super) fn algebraic_chord_rational_pair_result(
        &self,
        pair: &RegionCarrierPair,
        chord: &crate::BezierAlgebraicChord2,
        chord_index: usize,
        rational: &RationalBezier2,
        regular_component: Option<&BezierParallelRationalComponent2>,
        shared_source_parameter: Option<&CurveParameter2>,
    ) -> ExactCurveResult<Option<RegionPairResult>> {
        let other_index = if chord_index == pair.first_carrier_index {
            pair.second_carrier_index
        } else {
            pair.first_carrier_index
        };
        // Carriers from different operands can still share an exact vertex,
        // for example a boundary rebuilt from its own exported curves. The
        // kernel would rediscover that contact as a selected root and then
        // have to order it against an independently constructed endpoint.
        // A certified equal endpoint is owned here instead.
        let owned = if shared_source_parameter.is_none()
            && self.data.carriers[chord_index].operand != self.data.carriers[other_index].operand
        {
            self.cross_operand_chord_endpoint_contact(pair, chord, chord_index, other_index)?
        } else {
            None
        };
        let (owned_parameter, mut owned_contact) = owned.unzip();
        let shared_source_parameter = shared_source_parameter.or(owned_parameter.as_ref());
        let collinear_support = if let Some(line) =
            regular_component.and_then(BezierParallelRationalComponent2::support_line)
        {
            self.chord_line_noncollinearity(pair, chord, line, other_index)? == Some(false)
        } else {
            false
        };
        let mut linear_intersections = None;
        if !collinear_support && let Some(component) = regular_component {
            // Unit-chart projection is complete only when it covers the
            // retained range. Exterior ranges use the common domain replay.
            let unit = CurveParameterRange2::unit();
            let domain = CurveParameterDomain2::new(&unit, None);
            for endpoint in [
                component.regular_range().start(),
                component.regular_range().end(),
            ] {
                let contains = domain
                    .contains_finite_parameter(endpoint, &self.data.policy)
                    .map_err(|cause| self.invalid(other_index, cause))?;
                if self.optional_pair_decision(pair, contains)? != Some(true) {
                    return Ok(None);
                }
            }
            let linear = chord
                .exact_linear_rational_intersections(rational, &self.data.policy)
                .map_err(|cause| self.invalid(other_index, cause))?;
            linear_intersections = self.optional_pair_decision(pair, linear)?.flatten();
        }
        let intersections = if collinear_support {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-pair",
                "certified-rational-support-collinear",
            );
            let component =
                regular_component.expect("the regular component certified its line support");
            chord
                .collinear_rational_intersections_on_regular_component(
                    component,
                    shared_source_parameter,
                    &self.data.policy,
                )
                .map_err(|cause| self.invalid(other_index, cause))?
        } else if let Some(mut intersections) = linear_intersections {
            // Two finite straight supports have at most the owned seam as
            // an isolated contact when their authored carriers are adjacent.
            // Positive overlaps retain their full correspondence.
            if let BezierAlgebraicChordRationalIntersections2::Contacts(contacts) =
                &mut intersections
            {
                if self.authored_carriers_are_adjacent(pair) {
                    contacts.clear();
                } else if let (Some(owned), [isolated]) = (&mut owned_contact, contacts.as_slice())
                {
                    // Unlike general rational replay, affine replay does not
                    // exclude the known endpoint. The two segments have only
                    // this one visit. Keep its owned parameters and attach
                    // the crossing evidence from the full line kernel.
                    let sign = orient_tangent_cross_sign(
                        isolated.tangent_cross_sign(),
                        chord_index == pair.first_carrier_index,
                    );
                    owned.tangent_cross_sign = Some(sign);
                    owned.certified_transverse = sign != RealSign::Zero;
                    contacts.clear();
                }
            }
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-pair",
                "exact-linear-parallel-chord-authority",
            );
            Classification::Decided(intersections)
        } else {
            chord
                .rational_intersections(
                    rational,
                    &CurveParameterRange2::new_validated(
                        self.data.carriers[other_index].start.clone(),
                        self.data.carriers[other_index].end.clone(),
                    ),
                    shared_source_parameter,
                    &self.data.policy,
                )
                .map_err(|cause| self.invalid(other_index, cause))?
        };
        let complete = match self.pair_classification(pair, intersections)? {
            Classification::Decided(BezierAlgebraicChordRationalIntersections2::Contacts(
                contacts,
            )) => Some((contacts, Vec::new())),
            Classification::Decided(BezierAlgebraicChordRationalIntersections2::Overlaps(
                overlaps,
            )) => Some((Vec::new(), overlaps)),
            Classification::Decided(
                BezierAlgebraicChordRationalIntersections2::ContactsAndOverlaps {
                    contacts,
                    overlaps,
                },
            ) => Some((contacts, overlaps)),
            Classification::Decided(
                BezierAlgebraicChordRationalIntersections2::DegenerateProjection,
            ) => {
                return self
                    .uncertain_pair(pair, UncertaintyReason::Boundary)
                    .map(Some);
            }
            Classification::Decided(
                BezierAlgebraicChordRationalIntersections2::NotSourceRelated,
            ) => None,
            Classification::Uncertain(reason) => {
                return self.uncertain_pair(pair, reason).map(Some);
            }
        };
        let Some((contacts, overlaps)) = complete else {
            return Ok(None);
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-pair",
            if overlaps.is_empty() {
                if self.authored_carriers_are_adjacent(pair) {
                    "adjacent-source-complete"
                } else {
                    "source-complete"
                }
            } else {
                "collinear-overlap-complete"
            },
        );
        let chord_is_first = chord_index == pair.first_carrier_index;
        // Count the owned visit as well as the residual roots. A Vec of
        // contact records cannot occupy more than isize::MAX bytes.
        let mut retained =
            self.pair_workspace(pair, contacts.len() + usize::from(owned_contact.is_some()))?;
        retained.extend(contacts.into_iter().map(|contact| {
            let tangent_cross_sign =
                orient_tangent_cross_sign(contact.tangent_cross_sign(), chord_is_first);
            let chord_parameter =
                CurveParameter2::from_algebraic_chord(contact.chord_parameter().clone());
            let other_parameter = contact.other_parameter().clone();
            let (first_parameter, second_parameter) = if chord_is_first {
                (chord_parameter, other_parameter)
            } else {
                (other_parameter, chord_parameter)
            };
            RegionPairContactEvidence::direct(
                first_parameter,
                second_parameter,
                Some(contact.point().clone()),
                tangent_cross_sign != RealSign::Zero,
                Some(tangent_cross_sign),
            )
        }));
        let mut mapped = self.pair_workspace(pair, overlaps.len())?;
        for overlap in overlaps {
            let [chord_start, chord_end] = overlap.chord_range();
            let chord_range = CurveParameterRange2::new_validated(
                CurveParameter2::from_algebraic_chord(chord_start.clone()),
                CurveParameter2::from_algebraic_chord(chord_end.clone()),
            );
            let source_range = overlap.source_range().clone();
            let orientation = overlap.orientation();
            let (first_range, second_range) = if chord_is_first {
                (chord_range, source_range)
            } else {
                (source_range, chord_range)
            };
            mapped.push(CurveIntersectionOverlap2 {
                first_span_index: 0,
                second_span_index: 0,
                endpoint_inclusion: [true, true],
                parameter_correspondence: self.chord_overlap(pair, overlap, chord_is_first)?,
                first_range,
                second_range,
                orientation,
            });
        }
        retained.extend(owned_contact);
        Ok(Some(RegionPairResult {
            contacts: retained,
            overlaps: mapped,
            blockers: Vec::new(),
        }))
    }

    /// Finds a chord endpoint that exactly equals an endpoint of a carrier from
    /// the other operand, returning that carrier parameter and the contact.
    /// Equality is decided coordinate by coordinate under the strict counterpart. The contact
    /// makes no transversality claim, leaving local topology to the arrangement.
    /// A resource refusal during evaluation, comparison or inversion blocks the pair.
    pub(super) fn cross_operand_chord_endpoint_contact(
        &self,
        pair: &RegionCarrierPair,
        chord: &crate::BezierAlgebraicChord2,
        chord_index: usize,
        other_index: usize,
    ) -> ExactCurveResult<Option<(CurveParameter2, RegionPairContactEvidence)>> {
        let strict = self.data.policy.strict_counterpart();
        let other = &self.data.carriers[other_index];
        for parameter in [&other.start, &other.end] {
            let Some(scalar) = parameter.scalar() else {
                continue;
            };
            let Some(Some(point)) = optional_exact_proof(self.optional_carrier_predicate(
                pair,
                other_index,
                other.geometry.point_at(scalar, &self.data.policy),
            ))?
            else {
                continue;
            };
            for chord_end in [chord.start(), chord.end()] {
                let Some(end) = chord_end.coordinates() else {
                    continue;
                };
                let equal = |left: &Real, right: &Real| {
                    let matches = strict.strict_predicate_pass(|| {
                        crate::classify::compare_reals(left, right, &strict)
                            == Some(std::cmp::Ordering::Equal)
                    });
                    self.optional_pair_decision(pair, Classification::Decided(matches))
                };
                if equal(point.x(), end.x())? != Some(true)
                    || equal(point.y(), end.y())? != Some(true)
                {
                    continue;
                }
                let shared = CurvePoint2::from(end.clone());
                let Some(chord_parameter) = self
                    .optional_carrier_predicate(
                        pair,
                        chord_index,
                        chord.parameter_at_certified_point(shared.clone(), &self.data.policy),
                    )?
                    .flatten()
                else {
                    continue;
                };
                let chord_parameter = CurveParameter2::from_algebraic_chord(chord_parameter);
                let (first_parameter, second_parameter) = if chord_index == pair.first_carrier_index
                {
                    (chord_parameter, parameter.clone())
                } else {
                    (parameter.clone(), chord_parameter)
                };
                return Ok(Some((
                    parameter.clone(),
                    RegionPairContactEvidence::direct(
                        first_parameter,
                        second_parameter,
                        Some(shared),
                        false,
                        None,
                    ),
                )));
            }
        }
        self.optional_pair_decision(pair, Classification::Decided(None))
            .map(Option::flatten)
    }

    /// Intersect a finite retained chord with the selected range of an analytic
    /// parallel. A strict tangent-cross sign proves an authored shared endpoint
    /// is the sole contact, already owned by the loop. Otherwise use the retained
    /// incidence or rational-component evidence and preserve finite trim parameters.
    /// A refused side, order, component, line or intersection proof blocks the pair
    /// before a later specialization can publish a contact or overlap.
    pub(super) fn algebraic_chord_parallel_pair_result(
        &self,
        pair: &RegionCarrierPair,
        chord: &crate::BezierAlgebraicChord2,
        chord_index: usize,
        parallel: &BezierParallel2,
        parallel_index: usize,
    ) -> ExactCurveResult<RegionPairResult> {
        let parallel_carrier = &self.data.carriers[parallel_index];
        let retained_range = CurveParameterRange2::new_validated(
            parallel_carrier.start.clone(),
            parallel_carrier.end.clone(),
        );
        let retained_contact_result = |contacts: Vec<
            crate::bezier_offset::BezierAlgebraicChordParallelContact2,
        >| {
            let chord_is_first = chord_index == pair.first_carrier_index;
            let contacts = self.pair_values(
                pair,
                contacts.into_iter().map(|contact| {
                    let tangent_cross_sign =
                        orient_tangent_cross_sign(contact.tangent_cross_sign(), chord_is_first);
                    let chord_parameter =
                        CurveParameter2::from_algebraic_chord(contact.chord_parameter().clone());
                    let parallel_parameter = contact.parallel_parameter().clone();
                    let (first_parameter, second_parameter) = if chord_is_first {
                        (chord_parameter, parallel_parameter)
                    } else {
                        (parallel_parameter, chord_parameter)
                    };
                    RegionPairContactEvidence::direct(
                        first_parameter,
                        second_parameter,
                        Some(contact.point().clone()),
                        tangent_cross_sign != RealSign::Zero,
                        Some(tangent_cross_sign),
                    )
                }),
            )?;
            Ok(RegionPairResult {
                contacts,
                overlaps: Vec::new(),
                blockers: Vec::new(),
            })
        };
        let retained_monotone_contact_result =
            |contact: crate::bezier_offset::BezierAlgebraicChordRetainedParallelContact2| {
                let chord_is_first = chord_index == pair.first_carrier_index;
                let tangent_cross_sign =
                    orient_tangent_cross_sign(contact.tangent_cross_sign(), chord_is_first);
                let chord_parameter =
                    CurveParameter2::from_algebraic_chord(contact.chord_parameter().clone());
                let parallel_parameter = contact.parallel_parameter().clone();
                let (first_parameter, second_parameter) = if chord_is_first {
                    (chord_parameter, parallel_parameter)
                } else {
                    (parallel_parameter, chord_parameter)
                };
                Ok(RegionPairResult {
                    contacts: self.pair_values(
                        pair,
                        [RegionPairContactEvidence::direct(
                            first_parameter,
                            second_parameter,
                            Some(contact.point().clone()),
                            true,
                            Some(tangent_cross_sign),
                        )],
                    )?,
                    overlaps: Vec::new(),
                    blockers: Vec::new(),
                })
            };
        // Nonadjacent carriers have no authored endpoint to discharge.  Ask
        // the authoritative retained-support kernel first; monotonicity is a
        // completeness fallback for a support projection that stays blocked,
        // not a reason to spend exponential endpoint-refinement work before a
        // complete support answer that is already available.
        let mut authoritative_support_result = if self.authored_carriers_are_adjacent(pair) {
            None
        } else {
            Some(self.algebraic_chord_parallel_support_pair_result(
                pair,
                chord,
                chord_index,
                parallel,
                parallel_index,
            )?)
        };
        if authoritative_support_result
            .as_ref()
            .is_some_and(|result| result.blockers.is_empty())
        {
            return Ok(authoritative_support_result
                .take()
                .expect("the complete support result was retained above"));
        }
        {
            let monotonic = chord
                .parallel_tangent_cross_sign_on_region_range(
                    parallel,
                    &retained_range,
                    &self.data.policy,
                )
                .map_err(|cause| self.invalid(parallel_index, cause))?;
            if let Some(monotonic_sign @ (RealSign::Positive | RealSign::Negative)) =
                self.optional_pair_decision(pair, monotonic)?
            {
                if self.authored_carriers_are_adjacent(pair) {
                    // The authored chain already owns one common endpoint. A
                    // strict support-incidence derivative over the complete
                    // retained span proves that this is its only contact.
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-chord-pair",
                        "adjacent-parallel-monotone-complete",
                    );
                    return Ok(RegionPairResult::empty());
                }
                let endpoint_side = |parameter: &CurveParameter2| {
                    let side = self.data.policy.strict_predicate_pass(|| {
                        let point = decided!(parallel.point_evidence_on_regular_range(
                            parameter,
                            &retained_range,
                            &self.data.policy,
                        )?, Ok);
                        #[cfg(test)]
                        let debug_kind = |point: &CurvePoint2| {
                            match point {
CurvePoint2(CurvePointData2::Polynomial(_)) => "polynomial",
CurvePoint2(CurvePointData2::RationalImage(_)) => "rational-image",
                                CurvePoint2(CurvePointData2::Exact(_)) => "exact",
                                CurvePoint2(CurvePointData2::Algebraic(_)) => {
                                    "algebraic"
                                }
                                CurvePoint2(CurvePointData2::AlgebraicChordPair(_)) => {
                                    "pair"
                                }
                                CurvePoint2(CurvePointData2::AlgebraicCuspChord(_)) => {
                                    "cusp"
                                }
                                CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)) => {
                                    "derived"
                                }
                                CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)) => {
                                    "parallel"
                                }
                                CurvePoint2(CurvePointData2::AnalyticParallel(_)) => {
                                    "analytic"
                                }
                                CurvePoint2(CurvePointData2::Similarity(_) | CurvePointData2::Endpoint(_)) => {
                                    "similarity"
                                }
                            }
                        };
                        let retained_side =
                            chord.retained_procedural_point_side(&point, &self.data.policy)?;
                        #[cfg(test)]
                        if std::env::var_os("HYPERCURVE_DEBUG_PARALLEL_ENDPOINT_SIDE").is_some() {
                            eprintln!(
                                "parallel endpoint side point={} chord=({},{}) retained={retained_side:?}",
                                debug_kind(&point),
                                debug_kind(chord.start()),
                                debug_kind(chord.end()),
                            );
                        }
                        if let Some(side) = retained_side {
                            return Ok(Classification::Decided(side));
                        }
                        let interval = chord.strict_oriented_side_by_local_interval_refinement(
                            &point,
                            &self.data.policy,
                        )?;
                        #[cfg(test)]
                        if std::env::var_os("HYPERCURVE_DEBUG_PARALLEL_ENDPOINT_SIDE").is_some() {
                            eprintln!("parallel endpoint local interval={interval:?}");
                        }
                        if interval.is_decided() || interval.is_resource_failure() {
                            return Ok(interval);
                        }
                        if chord.certified_unit_tangent().is_some() {
                            return Ok(chord.certified_tangent_side(&point, &self.data.policy));
                        }
                        Ok(Classification::Uncertain(UncertaintyReason::Predicate))
                    }).map_err(|cause| self.invalid(chord_index, cause))?;
                    self.optional_pair_decision(pair, side)
                };
                let mut sides = [
                    endpoint_side(retained_range.start())?,
                    endpoint_side(retained_range.end())?,
                ];
                // A strict derivative sign orders the two endpoint
                // incidences. If one retained endpoint has a nonzero side and
                // moving to the unknown endpoint changes incidence in that
                // same direction, the unknown endpoint has the same side.
                // This consumes only monotonicity and one compact contact
                // certificate; no endpoint coordinate is materialized.
                for known_index in 0..2 {
                    let unknown_index = 1 - known_index;
                    let Some(known_side) = sides[known_index] else {
                        continue;
                    };
                    if sides[unknown_index].is_some() {
                        continue;
                    }
                    let order = retained_range
                        .start()
                        .cmp_by_refinement(retained_range.end(), &self.data.policy)
                        .map_err(|cause| self.invalid(parallel_index, cause))?;
                    let Some(
                        parameter_order @ (std::cmp::Ordering::Less | std::cmp::Ordering::Greater),
                    ) = self.optional_pair_decision(pair, order)?
                    else {
                        continue;
                    };
                    let end_minus_start = if parameter_order == std::cmp::Ordering::Less {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    };
                    let unknown_minus_known = if unknown_index == 1 {
                        end_minus_start
                    } else {
                        match end_minus_start {
                            RealSign::Positive => RealSign::Negative,
                            RealSign::Negative => RealSign::Positive,
                            RealSign::Zero => unreachable!("a strict parameter order is nonzero"),
                        }
                    };
                    let difference_sign = if monotonic_sign == unknown_minus_known {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    };
                    let known_sign = match known_side {
                        LineSide::Left => RealSign::Positive,
                        LineSide::On => RealSign::Zero,
                        LineSide::Right => RealSign::Negative,
                    };
                    if known_sign == RealSign::Zero || known_sign == difference_sign {
                        sides[unknown_index] = Some(LineSide::from_real_sign(difference_sign));
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "algebraic-chord-pair",
                            "parallel-monotone-endpoint-order",
                        );
                    }
                }
                if matches!(
                    sides,
                    [Some(LineSide::Left), Some(LineSide::Left)]
                        | [Some(LineSide::Right), Some(LineSide::Right)]
                ) {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-chord-pair",
                        "parallel-monotone-one-sided",
                    );
                    return Ok(RegionPairResult::empty());
                }
                // A strictly monotone incidence vanishes at most once. With
                // one endpoint exactly on the support and the other strictly
                // off it, that endpoint is the only possible contact; it is a
                // contact exactly when it also lies on the finite chord.
                let on_endpoint = match sides {
                    [Some(LineSide::On), Some(LineSide::Left | LineSide::Right)] => {
                        Some(retained_range.start())
                    }
                    [Some(LineSide::Left | LineSide::Right), Some(LineSide::On)] => {
                        Some(retained_range.end())
                    }
                    _ => None,
                };
                if let Some(parameter) = on_endpoint
                    && let Some(point) = self.optional_pair_decision(
                        pair,
                        parallel
                            .point_evidence_on_regular_range(
                                parameter,
                                &retained_range,
                                &self.data.policy,
                            )
                            .map_err(|cause| self.invalid(parallel_index, cause))?,
                    )?
                    && let Some(chord_parameter) = self.optional_pair_decision(
                        pair,
                        chord
                            .parameter_at_certified_point(point.clone(), &self.data.policy)
                            .map_err(|cause| self.invalid(chord_index, cause))?,
                    )?
                {
                    let Some(chord_parameter) = chord_parameter else {
                        return Ok(RegionPairResult::empty());
                    };
                    let chord_parameter = CurveParameter2::from_algebraic_chord(chord_parameter);
                    let (first_parameter, second_parameter) =
                        if chord_index == pair.first_carrier_index {
                            (chord_parameter, parameter.clone())
                        } else {
                            (parameter.clone(), chord_parameter)
                        };
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-chord-pair",
                        "parallel-monotone-endpoint-incidence",
                    );
                    return Ok(RegionPairResult {
                        contacts: self.pair_values(
                            pair,
                            [RegionPairContactEvidence::direct(
                                first_parameter,
                                second_parameter,
                                Some(point),
                                false,
                                None,
                            )],
                        )?,
                        overlaps: Vec::new(),
                        blockers: Vec::new(),
                    });
                }
                if let [
                    Some(first @ (LineSide::Left | LineSide::Right)),
                    Some(second @ (LineSide::Left | LineSide::Right)),
                ] = sides
                    && first != second
                {
                    let contact = chord
                        .retained_monotone_parallel_contact_on_region_range(
                            parallel,
                            &retained_range,
                            [first, second],
                            monotonic_sign,
                            &self.data.policy,
                        )
                        .map_err(|cause| self.invalid(parallel_index, cause))?;
                    match self.optional_pair_decision(pair, contact)? {
                        Some(Some(contact)) => {
                            return retained_monotone_contact_result(contact);
                        }
                        Some(None) => {
                            return Ok(RegionPairResult::empty());
                        }
                        None => {}
                    }
                }
            }
        }
        // Carrier representation is structural. Probe it under STRICT so
        // APPROXIMATE_512 remains terminal evidence rather than dispatch. A
        // source-stationary line can have a different exact rational component
        // on each regular side; that branch component preserves the authored
        // analytic parameter and therefore enters the same rational overlap
        // authority as an ordinary PH carrier.
        let rational = parallel
            .exact_rational_parallel_component_on_regular_range(
                &retained_range,
                &CurveContext::STRICT,
            )
            .map_err(|cause| self.invalid(parallel_index, cause))?;
        if let Some(rational) = self.optional_pair_decision(pair, rational)?.flatten() {
            let shared_source_parameter = self
                .authored_carrier_shared_endpoints(
                    pair.first_carrier_index,
                    pair.second_carrier_index,
                )
                .map(|(first_at_start, second_at_start)| {
                    let parallel_at_start = if parallel_index == pair.first_carrier_index {
                        first_at_start
                    } else {
                        second_at_start
                    };
                    if parallel_at_start {
                        carrier_traversal_start(parallel_carrier)
                    } else {
                        carrier_traversal_end(parallel_carrier)
                    }
                });
            if let Some(result) = self.algebraic_chord_rational_pair_result(
                pair,
                chord,
                chord_index,
                rational.curve(),
                Some(&rational),
                shared_source_parameter,
            )? {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-pair",
                    "analytic-parallel-strict-rational-component",
                );
                if result.blockers.is_empty() {
                    return Ok(result);
                }
                // A STRICT rational component is a representation fast path,
                // not a completeness boundary. Selected endpoint fields can
                // make its general rational replay inconclusive even though
                // the retained analytic support decides the same carrier.
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-pair",
                    "rational-component-fallback",
                );
            }
        }
        let support_result = match authoritative_support_result.take() {
            Some(result) => result,
            None => self.algebraic_chord_parallel_support_pair_result(
                pair,
                chord,
                chord_index,
                parallel,
                parallel_index,
            )?,
        };
        if support_result.blockers.is_empty() {
            return Ok(support_result);
        }
        {
            let retained = chord
                .parallel_intersections_on_regular_range(
                    parallel,
                    &retained_range,
                    &self.data.policy,
                )
                .map_err(|cause| self.invalid(parallel_index, cause))?;
            let contacts = match self.pair_classification(pair, retained)? {
                Classification::Decided(BezierAlgebraicChordParallelIntersections2::Contacts(
                    contacts,
                )) => Some(contacts),
                Classification::Decided(
                    BezierAlgebraicChordParallelIntersections2::CoincidentSupportComponent {
                        ..
                    }
                    | BezierAlgebraicChordParallelIntersections2::DegenerateProjection,
                ) if chord.exact_line().is_none() => {
                    return self.uncertain_pair(pair, UncertaintyReason::Boundary);
                }
                Classification::Uncertain(reason) if chord.exact_line().is_none() => {
                    return self.uncertain_pair(pair, reason);
                }
                Classification::Decided(
                    BezierAlgebraicChordParallelIntersections2::CoincidentSupportComponent {
                        ..
                    }
                    | BezierAlgebraicChordParallelIntersections2::DegenerateProjection,
                )
                | Classification::Uncertain(_) => None,
            };
            if let Some(contacts) = contacts {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-pair",
                    "analytic-parallel-retained-support",
                );
                return retained_contact_result(contacts);
            }
        }
        let Some(chord_line) = chord.exact_line() else {
            unreachable!("the retained-support path owns non-represented chords");
        };
        let line_curve = BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(chord_line.clone())
                .map_err(|cause| self.invalid(chord_index, cause))?,
        );
        let chord_is_first = chord_index == pair.first_carrier_index;
        let parallel_is_first = parallel_index == pair.first_carrier_index;
        let chord_parameter = |point: CurvePoint2| match self.pair_classification(
            pair,
            chord
                .parameter_at_certified_point(point, &self.data.policy)
                .map_err(|cause| self.invalid(chord_index, cause))?,
        )? {
            Classification::Decided(Some(parameter)) => Ok(Classification::Decided(
                CurveParameter2::from_algebraic_chord(parameter),
            )),
            Classification::Decided(None) => Err(self.invalid(
                chord_index,
                CurveError::Topology(
                    "an analytic-parallel contact was outside its finite chord".into(),
                ),
            )),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        };

        // Preserve the cheaper univariate supporting-line route whenever all
        // retained contacts have directly represented parallel parameters.
        let regular_range = parallel_carrier
            .start
            .as_bezier_parameter()
            .zip(parallel_carrier.end.as_bezier_parameter())
            .map(|_| {
                CurveParameterRange2::new_validated(
                    parallel_carrier.start.clone(),
                    parallel_carrier.end.clone(),
                )
            });
        let line_result = self.parallel_line_pair_result(
            pair,
            parallel,
            parallel_index,
            &line_curve,
            parallel_is_first,
            regular_range.as_ref(),
        )?;
        if let Some(mut result) = self.optional_pair_decision(pair, line_result)?.flatten() {
            for contact in &mut result.contacts {
                let Some(point) = contact.point.clone() else {
                    return Err(self.invalid(
                        parallel_index,
                        CurveError::Topology(
                            "a direct parallel/line contact lost its exact point evidence".into(),
                        ),
                    ));
                };
                let parameter = match chord_parameter(point)? {
                    Classification::Decided(parameter) => parameter,
                    Classification::Uncertain(reason) => return self.uncertain_pair(pair, reason),
                };
                if chord_is_first {
                    contact.first_parameter = parameter;
                } else {
                    contact.second_parameter = parameter;
                }
            }
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-pair",
                "analytic-parallel-line",
            );
            return Ok(result);
        }

        let rational_line = RationalBezier2::try_from_subcurve(&line_curve)
            .map_err(|cause| self.invalid(chord_index, cause))?;
        let intersections = parallel
            .intersections(&rational_line, &self.data.policy)
            .map_err(|cause| self.invalid(parallel_index, cause))?;
        let intersections = match self.pair_classification(pair, intersections)? {
            Classification::Decided(intersections) => intersections,
            Classification::Uncertain(reason) => return self.uncertain_pair(pair, reason),
        };
        let mut contacts = self.pair_workspace(pair, intersections.contacts().len())?;
        for contact in intersections.contacts() {
            let chord_parameter = match chord_parameter(contact.point().clone())? {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => return self.uncertain_pair(pair, reason),
            };
            let parallel_parameter = CurveParameter2::from(contact.parallel_parameter().clone());
            let tangent_cross_sign = contact
                .tangent_cross_sign()
                .map(|sign| orient_tangent_cross_sign(sign, parallel_is_first));
            let (first_parameter, second_parameter) = if chord_is_first {
                (chord_parameter, parallel_parameter)
            } else {
                (parallel_parameter, chord_parameter)
            };
            contacts.push(RegionPairContactEvidence::direct(
                first_parameter,
                second_parameter,
                Some(contact.point().clone()),
                contact.is_certified_transverse(),
                tangent_cross_sign,
            ));
        }
        let mut overlaps = self.pair_workspace(pair, intersections.overlaps().len())?;
        for overlap in intersections.overlaps() {
            let chord_endpoint = |parameter: &BezierParameter2| {
                let point = decided!(
                    exact_contact_point_evidence(&rational_line, parameter, &self.data.policy,)
                        .map_err(|cause| self.invalid(chord_index, cause))?,
                    Ok
                );
                chord_parameter(point)
            };
            let chord_start = match self
                .pair_classification(pair, chord_endpoint(overlap.second_range().start())?)?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => return self.uncertain_pair(pair, reason),
            };
            let chord_end = match self
                .pair_classification(pair, chord_endpoint(overlap.second_range().end())?)?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => return self.uncertain_pair(pair, reason),
            };
            let chord_range = CurveParameterRange2::new_validated(chord_start, chord_end);
            let parallel_range =
                CurveParameterRange2::from_bezier_range(overlap.first_range().clone());
            let image = self
                .overlap_rational_image(parallel_index)?
                .ok_or_else(|| self.blocked(parallel_index, UncertaintyReason::Unsupported))?;
            let correspondence = self.chord_overlap(
                pair,
                BezierAlgebraicChordRationalOverlap2::from_certified_ranges(
                    chord.clone(),
                    image,
                    [chord_range.start(), chord_range.end()].map(|p| {
                        p.as_algebraic_chord()
                            .expect("certified chord range")
                            .clone()
                    }),
                    parallel_range.clone(),
                    overlap.orientation(),
                ),
                chord_is_first,
            )?;
            let (first_range, second_range) = if chord_is_first {
                (chord_range, parallel_range)
            } else {
                (parallel_range, chord_range)
            };
            overlaps.push(CurveIntersectionOverlap2 {
                first_span_index: 0,
                second_span_index: 0,
                endpoint_inclusion: [true, true],
                first_range,
                second_range,
                orientation: overlap.orientation(),
                parameter_correspondence: correspondence,
            });
        }
        let blockers = self.parallel_blockers(
            pair,
            !intersections.parameter_components().is_empty(),
            !intersections.is_complete(),
        )?;
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-pair",
            "analytic-parallel-general",
        );
        Ok(RegionPairResult {
            contacts,
            overlaps,
            blockers,
        })
    }

    /// Resolve a retained chord against the signed parallel's supporting-line
    /// equation. After a sign decline, unsigned roots can only exclude contact
    /// when their bounds miss the finite chord or their selected point lies
    /// strictly to one side. Replay surviving candidates on the signed branch.
    /// Orient the retained tangent determinant in operand order. An odd
    /// crossing with a parallel tangent has no common neighboring side.
    /// A refusal of work or storage ends this pair's optional proofs.
    pub(super) fn algebraic_chord_parallel_support_pair_result(
        &self,
        pair: &RegionCarrierPair,
        chord: &crate::BezierAlgebraicChord2,
        chord_index: usize,
        parallel: &BezierParallel2,
        parallel_index: usize,
    ) -> ExactCurveResult<RegionPairResult> {
        let parallel_carrier = &self.data.carriers[parallel_index];
        let regular_range = CurveParameterRange2::new_validated(
            parallel_carrier.start.clone(),
            parallel_carrier.end.clone(),
        );
        let Some(support_line) = self
            .optional_carrier_predicate(
                pair,
                chord_index,
                chord
                    .support_line(&self.data.policy)
                    .map(Classification::Decided),
            )?
            .flatten()
        else {
            return self.uncertain_pair(pair, UncertaintyReason::Unsupported);
        };
        let mut authored_direction = None;
        for contact in chord.parallel_tangent_contacts() {
            let tangent = contact
                .parallel()
                .source_tangent_at(contact.parameter(), &self.data.policy)
                .map_err(|cause| self.invalid(chord_index, cause))?;
            let Some(tangent) = self.optional_pair_decision(pair, tangent)? else {
                continue;
            };
            authored_direction = Some(if contact.parallel_fragment_reversed() {
                (-tangent.0, -tangent.1)
            } else {
                tangent
            });
            break;
        }
        let (direction_x, direction_y) = if let Some(direction) =
            authored_direction.or_else(|| chord.certified_unit_tangent())
        {
            direction
        } else {
            // `strict_provenance_support_line` preserves the chord's
            // traversal orientation. Its exact nonzero delta is therefore
            // the direction authority for a canonicalized procedural
            // bevel even when no separately normalized unit tangent was
            // retained on the chord.
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-pair",
                "provenance-support-direction",
            );
            support_line.delta()
        };
        let directed_line = LineSeg2::try_new(
            support_line.start().clone(),
            support_line
                .start()
                .translated(direction_x.clone(), direction_y.clone()),
        )
        .map_err(|cause| self.invalid(chord_index, cause))?;
        let authored_contact = self.authored_parallel_support_contact(
            pair,
            parallel,
            parallel_index,
            &direction_x,
            &direction_y,
            Some(&regular_range),
        )?;
        let authored_crossing = authored_contact.as_ref().and_then(|(parameter, cross)| {
            let direction = match cross {
                RealSign::Positive => BezierLineCrossingDirection::NegativeToPositive,
                RealSign::Negative => BezierLineCrossingDirection::PositiveToNegative,
                RealSign::Zero => return None,
            };
            Some((parameter, direction))
        });
        let certified_tangent_contacts =
            self.parallel_line_tangencies(pair, parallel, chord.parallel_tangent_contacts())?;
        let certified_tangent_parameters = self.parallel_tangent_parameters(
            pair,
            &certified_tangent_contacts,
            authored_contact.as_ref(),
        )?;
        let relation_on_retained_range = |deep_branch_refinement| {
            parallel
                .relation_to_supporting_line_on_regular_range_with_certified_contacts(
                    &directed_line,
                    &regular_range,
                    authored_crossing,
                    &certified_tangent_parameters,
                    deep_branch_refinement,
                    &self.data.policy,
                )
                .map(crate::policy::classification_after_work)
        };
        let relation = match relation_on_retained_range(false)
            .map_err(|cause| self.invalid(parallel_index, cause))?
        {
            Classification::Decided(relation) => relation,
            Classification::Uncertain(reason) => {
                if reason != UncertaintyReason::RealSign {
                    return self.uncertain_pair(pair, reason);
                }
                let unsigned = parallel
                    .supporting_line_squared_incidence(
                        &directed_line,
                        &regular_range,
                        &self.data.policy,
                    )
                    .map_err(|cause| self.invalid(parallel_index, cause))?;
                let Some(crate::BezierParallelIncidence2::Parameters(unsigned)) =
                    self.optional_pair_decision(pair, unsigned)?
                else {
                    return self.uncertain_pair(pair, reason);
                };
                let mut finite_candidate = false;
                for parameter in unsigned {
                    let mut disjoint = false;
                    for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256] {
                        let point_bounds = self.optional_pair_decision(
                            pair,
                            parallel.point_bounds_at_parameter(
                                &parameter,
                                refinement_steps,
                                &self.data.policy,
                            ),
                        )?;
                        let chord_bounds = self.optional_pair_decision(
                            pair,
                            chord
                                .conservative_bounds_refined(refinement_steps, &self.data.policy)
                                .map_err(|cause| self.invalid(chord_index, cause))?,
                        )?;
                        let (Some(point_bounds), Some(chord_bounds)) = (point_bounds, chord_bounds)
                        else {
                            continue;
                        };
                        let overlap =
                            point_bounds.overlaps_with_policy(&chord_bounds, &self.data.policy);
                        if self.optional_pair_decision(pair, overlap)? == Some(false) {
                            disjoint = true;
                            break;
                        }
                    }
                    if !disjoint {
                        let selected_point =
                            crate::CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new(
                                parallel.clone(),
                                parameter.clone(),
                                &self.data.policy,
                            ));
                        let selected_side = chord
                            .strict_oriented_side_by_fast_refinement(
                                &selected_point,
                                &self.data.policy,
                            )
                            .map_err(|cause| self.invalid(chord_index, cause))?;
                        if matches!(
                            self.optional_pair_decision(pair, selected_side)?,
                            Some(
                                crate::classify::LineSide::Left | crate::classify::LineSide::Right
                            )
                        ) {
                            disjoint = true;
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-chord-pair",
                                "opposite-parallel-branch-by-retained-side",
                            );
                        }
                    }
                    if !disjoint {
                        finite_candidate = true;
                    }
                }
                if !finite_candidate {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-chord-pair",
                        "unsigned-support-candidates-outside-chord",
                    );
                    return Ok(RegionPairResult::empty());
                }
                match relation_on_retained_range(true)
                    .map_err(|cause| self.invalid(parallel_index, cause))?
                {
                    Classification::Decided(relation) => relation,
                    Classification::Uncertain(reason) => return self.uncertain_pair(pair, reason),
                }
            }
        };
        let line_contacts = match relation {
            BezierLineContactRelation::ControlHullDisjoint { .. }
            | BezierLineContactRelation::NoContact => return Ok(RegionPairResult::empty()),
            BezierLineContactRelation::OnSupportingLine => {
                return self.uncertain_pair(pair, UncertaintyReason::Boundary);
            }
            BezierLineContactRelation::Contacts { contacts } => contacts,
        };
        let chord_is_first = chord_index == pair.first_carrier_index;
        let mut contacts = self.pair_workspace(pair, line_contacts.len())?;
        for contact in line_contacts {
            if contact.parameter().scalar().is_some_and(|parameter| {
                authored_contact
                    .as_ref()
                    .is_some_and(|(authored, _)| parameter == authored)
            }) {
                continue;
            }
            let certified = contact.parameter().scalar().and_then(|parameter| {
                certified_tangent_contacts
                    .iter()
                    .find(|certified| certified.parameter() == parameter)
            });
            let (point, chord_parameter) = if let Some(certified) = certified {
                match certified.line_endpoint() {
                    BezierEndpoint::Start => (chord.start().clone(), chord.start_parameter()),
                    BezierEndpoint::End => (chord.end().clone(), chord.end_parameter()),
                }
            } else {
                let point = match parallel
                    .point_evidence_on_regular_range(
                        &contact.parameter().clone().into(),
                        &regular_range,
                        &self.data.policy,
                    )
                    .map_err(|cause| self.invalid(parallel_index, cause))?
                {
                    Classification::Decided(point) => point,
                    Classification::Uncertain(reason) => return self.uncertain_pair(pair, reason),
                };
                let chord_parameter = match chord
                    .parameter_at_certified_point(point.clone(), &self.data.policy)
                    .map_err(|cause| self.invalid(chord_index, cause))?
                {
                    Classification::Decided(Some(parameter)) => parameter,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return self.uncertain_pair(pair, reason);
                    }
                };
                (point, chord_parameter)
            };
            let (chord_cross_parallel, tangent_topology) = if let Some(parallel_side_of_chord) =
                contact.tangent_side()
            {
                let tangent_relation = parallel
                    .vector_tangent_cross_and_dot_signs_on_regular_range(
                        &contact.parameter().clone().into(),
                        &direction_x,
                        &direction_y,
                        &regular_range,
                        &self.data.policy,
                    );
                let (cross, dot) = match tangent_relation
                    .map_err(|cause| self.invalid(parallel_index, cause))?
                {
                    Classification::Decided(signs) => signs,
                    Classification::Uncertain(reason) => return self.uncertain_pair(pair, reason),
                };
                if cross != RealSign::Zero || dot == RealSign::Zero {
                    return Err(self.invalid(
                        parallel_index,
                        CurveError::Topology(
                            "supporting-line tangency disagreed with its tangent relation".into(),
                        ),
                    ));
                }
                let opposite = |side| match side {
                    LineSide::Left => LineSide::Right,
                    LineSide::Right => LineSide::Left,
                    LineSide::On => unreachable!("a tangent neighbor side is strict"),
                };
                let second_side_of_first = if chord_is_first {
                    parallel_side_of_chord
                } else if dot == RealSign::Positive {
                    opposite(parallel_side_of_chord)
                } else {
                    parallel_side_of_chord
                };
                (Some(cross), Some((dot, second_side_of_first)))
            } else {
                (contact.tangent_cross_sign(), None)
            };
            let tangent_cross_sign =
                chord_cross_parallel.map(|cross| orient_tangent_cross_sign(cross, chord_is_first));
            let chord_parameter = CurveParameter2::from_algebraic_chord(chord_parameter);
            let parallel_parameter = CurveParameter2::from(contact.parameter().clone());
            let (first_parameter, second_parameter) = if chord_is_first {
                (chord_parameter, parallel_parameter)
            } else {
                (parallel_parameter, chord_parameter)
            };
            let evidence = RegionPairContactEvidence::direct(
                first_parameter,
                second_parameter,
                Some(point),
                tangent_cross_sign.is_some_and(|sign| sign != RealSign::Zero),
                tangent_cross_sign,
            );
            contacts.push(match tangent_topology {
                Some((dot, side)) => evidence.with_tangent_topology(dot, side),
                None => evidence,
            });
        }
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(self.blocked_pair(pair, UncertaintyReason::BudgetExhausted));
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-pair",
            "analytic-parallel-certified-support",
        );
        Ok(RegionPairResult {
            contacts,
            overlaps: Vec::new(),
            blockers: Vec::new(),
        })
    }

    /// Intersect a cusp semicircle with the rational operand on its retained range.
    /// Interior contacts use the conic parameter map or their selected solution fiber.
    /// Report cross signs in operand order, retain overlap correspondences, and carry an
    /// unsupported blocker when the projection degenerates. A parallel can
    /// use the rational result as a shortcut. Return resource failures as
    /// pair errors before that caller can retry on the analytic support.
    pub(super) fn algebraic_cusp_rational_pair_result(
        &self,
        pair: &RegionCarrierPair,
        cusp: &crate::BezierAlgebraicCuspSemicircleFragment2,
        rational: &RationalBezier2,
        cusp_is_first: bool,
    ) -> ExactCurveResult<RegionPairResult> {
        let other = &self.data.carriers[if cusp_is_first {
            pair.second_carrier_index
        } else {
            pair.first_carrier_index
        }];
        let range = CurveParameterRange2::new_validated(other.start.clone(), other.end.clone());
        let discovery = cusp
            .semicircle()
            .rational_intersections_with_parameter_map(rational, &range, &self.data.policy)
            .map_err(|cause| self.invalid(pair.first_carrier_index, cause))?;
        let (intersections, parameter_map) = match self.pair_classification(pair, discovery)? {
            Classification::Decided(result) => result,
            Classification::Uncertain(reason) => {
                return self.uncertain_pair(pair, reason);
            }
        };
        match intersections {
            BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped { contacts, overlaps } => {
                let mut retained = self.pair_workspace(pair, contacts.len())?;
                for contact in contacts {
                    let cusp_parameter =
                        contact.location.endpoint_parameter().unwrap_or_else(|| {
                            parameter_map
                                .as_ref()
                                .expect(
                                    "an interior cusp/rational contact retains its parameter map",
                                )
                                .contact_parameter(&contact)
                        });
                    let tangent_cross_sign =
                        orient_tangent_cross_sign(contact.tangent_cross_sign, cusp_is_first);
                    let (first_parameter, second_parameter) = if cusp_is_first {
                        (
                            CurveParameter2::from_algebraic_cusp(cusp_parameter),
                            contact.other_parameter,
                        )
                    } else {
                        (
                            contact.other_parameter,
                            CurveParameter2::from_algebraic_cusp(cusp_parameter),
                        )
                    };
                    retained.push(RegionPairContactEvidence::direct(
                        first_parameter,
                        second_parameter,
                        Some(contact.point),
                        tangent_cross_sign != RealSign::Zero,
                        Some(tangent_cross_sign),
                    ));
                }
                Ok(RegionPairResult {
                    contacts: retained,
                    overlaps: self.pair_values(
                        pair,
                        overlaps.into_iter().map(|source| {
                            circle_overlap_evidence(
                                CurveCircleOverlap2::Mapped(source),
                                cusp_is_first,
                            )
                        }),
                    )?,
                    blockers: Vec::new(),
                })
            }
            BezierAlgebraicCuspSemicircleRationalIntersections2::SelectedFiber {
                contacts,
                overlaps,
            } => self.selected_fiber_cusp_result(pair, contacts, overlaps, cusp_is_first),
            BezierAlgebraicCuspSemicircleRationalIntersections2::DegenerateProjection => {
                self.uncertain_pair(pair, UncertaintyReason::Unsupported)
            }
        }
    }

    /// Transport semicircle contacts and overlaps from the selected solution fiber. Each
    /// contact keeps its correlated point and both parameters in arrangement operand order.
    /// Reserve each output list before converting its correlated witnesses.
    /// If a point owner cannot be published, discard the prefix and block this pair.
    fn selected_fiber_cusp_result(
        &self,
        pair: &RegionCarrierPair,
        contacts: Vec<BezierAlgebraicCuspSemicircleSelectedFiberContact2>,
        overlaps: Vec<BezierAlgebraicCuspSemicircleSelectedFiberRationalOverlap2>,
        cusp_is_first: bool,
    ) -> ExactCurveResult<RegionPairResult> {
        let mut retained = self.pair_workspace(pair, contacts.len())?;
        for contact in contacts {
            let cusp_parameter = CurveParameter2::from_algebraic_cusp(contact.cusp_parameter());
            let other_parameter =
                CurveParameter2::from_selected_fiber(contact.other_parameter().clone());
            let tangent_cross_sign =
                orient_tangent_cross_sign(contact.tangent_cross_sign(), cusp_is_first);
            let (first_parameter, second_parameter) = if cusp_is_first {
                (cusp_parameter, other_parameter)
            } else {
                (other_parameter, cusp_parameter)
            };
            let point = contact.point_evidence().map_err(|cause| {
                self.blocked_pair(pair, crate::policy::projection_reason(cause))
            })?;
            retained.push(RegionPairContactEvidence::direct(
                first_parameter,
                second_parameter,
                Some(point),
                tangent_cross_sign != RealSign::Zero,
                Some(tangent_cross_sign),
            ));
        }
        Ok(RegionPairResult {
            contacts: retained,
            overlaps: self.pair_values(
                pair,
                overlaps.into_iter().map(|source| {
                    circle_overlap_evidence(CurveCircleOverlap2::Selected(source), cusp_is_first)
                }),
            )?,
            blockers: Vec::new(),
        })
    }

    /// Transport semicircle–parallel contacts to the arrangement. Orient cross signs and
    /// local tangent sides relative to the first operand while retaining the source point.
    /// Block the pair if its list cannot be reserved.
    fn retained_cusp_parallel_contacts_result(
        &self,
        pair: &RegionCarrierPair,
        contacts: Vec<BezierAlgebraicCuspSemicircleRetainedParallelContact2>,
        cusp_is_first: bool,
    ) -> ExactCurveResult<RegionPairResult> {
        let contacts = self.pair_values(
            pair,
            contacts.into_iter().map(|contact| {
                let cusp_parameter = CurveParameter2::from_algebraic_cusp(contact.cusp_parameter());
                let other_parameter = contact.other_parameter().clone();
                let tangent_cross_sign =
                    orient_tangent_cross_sign(contact.tangent_cross_sign(), cusp_is_first);
                let tangent_topology =
                    contact
                        .tangent_topology()
                        .and_then(|(dot, circle_side_of_parallel)| {
                            let opposite = |side| match side {
                                LineSide::Left => LineSide::Right,
                                LineSide::Right => LineSide::Left,
                                LineSide::On => LineSide::On,
                            };
                            let second_side_of_first = if cusp_is_first {
                                if dot == RealSign::Positive {
                                    opposite(circle_side_of_parallel)
                                } else {
                                    circle_side_of_parallel
                                }
                            } else {
                                circle_side_of_parallel
                            };
                            (second_side_of_first != LineSide::On)
                                .then_some((dot, second_side_of_first))
                        });
                let (first_parameter, second_parameter) = if cusp_is_first {
                    (cusp_parameter, other_parameter)
                } else {
                    (other_parameter, cusp_parameter)
                };
                let evidence = RegionPairContactEvidence::direct(
                    first_parameter,
                    second_parameter,
                    Some(contact.point_evidence()),
                    tangent_cross_sign != RealSign::Zero,
                    Some(tangent_cross_sign),
                );
                match tangent_topology {
                    Some((dot, side)) => evidence.with_tangent_topology(dot, side),
                    None => evidence,
                }
            }),
        )?;
        Ok(RegionPairResult {
            contacts,
            overlaps: Vec::new(),
            blockers: Vec::new(),
        })
    }

    /// Order the branches at a mapped zero-cross contact. The circle
    /// certificate locates its center relative to the forward parallel.
    /// In the other operand order, use the parallel's turn and reverse the
    /// side for opposing tangents. Missing curvature or alignment leaves
    /// the exact visit intact. Refused work or storage blocks the pair.
    fn mapped_parallel_tangent_topology(
        &self,
        pair: &RegionCarrierPair,
        circle_first: bool,
        circle: &crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        parallel: &BezierParallel2,
        contact: &crate::bezier_offset::BezierAlgebraicCuspSemicircleParallelContact2,
    ) -> ExactCurveResult<Option<(RealSign, LineSide)>> {
        let circle_index = if circle_first {
            pair.first_carrier_index
        } else {
            pair.second_carrier_index
        };
        let topology =
            circle.parallel_contact_endpoint_tangent_topology(parallel, contact, &self.data.policy);
        #[cfg(test)]
        let topology = certified_successor_tests::tangent_proof(topology);
        let Some(Some((dot, circle_side))) =
            self.optional_carrier_predicate(pair, circle_index, topology)?
        else {
            return Ok(None);
        };
        if dot == RealSign::Zero {
            return Ok(None);
        }
        if !circle_first {
            return Ok(Some((dot, circle_side)));
        }
        let side = parallel.tangent_side_at(&contact.parallel_parameter, &self.data.policy);
        #[cfg(test)]
        let side = certified_successor_tests::tangent_proof(side);
        let side = match self.optional_carrier_predicate(pair, pair.second_carrier_index, side)? {
            Some(LineSide::Left) if dot == RealSign::Negative => LineSide::Right,
            Some(LineSide::Right) if dot == RealSign::Negative => LineSide::Left,
            Some(LineSide::On) | None => return Ok(None),
            Some(side) => side,
        };
        Ok(Some((dot, side)))
    }

    /// Place previously computed semicircle–chord contacts in operand order with their
    /// original points and parameters. At tangency, attach the tangent dot sign and the
    /// second curve's side of the first when the local proof resolves them. The contact
    /// itself survives an unresolved geometric hint. A refused predicate
    /// or a refused reservation for the output stops the pair before
    /// any contact can enter the split table.
    fn retained_cusp_chord_pair_result(
        &self,
        cusp: &crate::BezierAlgebraicCuspSemicircleFragment2,
        chord: &crate::BezierAlgebraicChord2,
        pair: &RegionCarrierPair,
        cusp_is_first: bool,
        contacts: impl ExactSizeIterator<Item = BezierAlgebraicCuspSemicircleRetainedChordContact2>,
    ) -> ExactCurveResult<RegionPairResult> {
        let chord_index = if cusp_is_first {
            pair.second_carrier_index
        } else {
            pair.first_carrier_index
        };
        let mut retained = self.pair_workspace(pair, contacts.len())?;
        for contact in contacts {
            let tangent_cross_sign =
                orient_tangent_cross_sign(contact.tangent_cross_sign, cusp_is_first);
            let tangent_topology = if contact.tangent_cross_sign == RealSign::Zero {
                let topology =
                    contact.tangent_topology(cusp.semicircle(), chord, &self.data.policy);
                #[cfg(test)]
                let topology = certified_successor_tests::tangent_proof(topology);
                match self
                    .optional_carrier_predicate(pair, chord_index, topology)?
                    .flatten()
                {
                    Some((dot, circle_side_of_chord)) => {
                        let opposite = |side| match side {
                            LineSide::Left => LineSide::Right,
                            LineSide::Right => LineSide::Left,
                            LineSide::On => LineSide::On,
                        };
                        let second_side_of_first = if cusp_is_first {
                            if dot == RealSign::Positive {
                                opposite(circle_side_of_chord)
                            } else {
                                circle_side_of_chord
                            }
                        } else {
                            circle_side_of_chord
                        };
                        (second_side_of_first != LineSide::On)
                            .then_some((dot, second_side_of_first))
                    }
                    None => None,
                }
            } else {
                None
            };
            let chord_parameter = CurveParameter2::from_algebraic_chord(contact.chord_parameter);
            let (first_parameter, second_parameter) = if cusp_is_first {
                (
                    CurveParameter2::from_algebraic_cusp(contact.cusp_parameter),
                    chord_parameter,
                )
            } else {
                (
                    chord_parameter,
                    CurveParameter2::from_algebraic_cusp(contact.cusp_parameter),
                )
            };
            let evidence = RegionPairContactEvidence::direct(
                first_parameter,
                second_parameter,
                Some(contact.point),
                tangent_cross_sign != RealSign::Zero,
                Some(tangent_cross_sign),
            );
            retained.push(match tangent_topology {
                Some((dot, side)) => evidence.with_tangent_topology(dot, side),
                None => evidence,
            });
        }
        Ok(RegionPairResult {
            contacts: retained,
            overlaps: Vec::new(),
            blockers: Vec::new(),
        })
    }

    /// Recover the exact rational chart used to transport a positive-length overlap.
    /// A parallel must supply its chart on this carrier's retained regular range.
    /// An undecided conversion blocks the carrier and a decided absence returns `None`.
    pub(super) fn overlap_rational_image(
        &self,
        index: usize,
    ) -> ExactCurveResult<Option<RationalBezier2>> {
        let carrier = &self.data.carriers[index];
        let image = match &carrier.geometry {
            CurveSupport2::Parallel(parallel) => parallel
                .exact_rational_parallel_component_on_regular_range(
                    &carrier.range(),
                    &self.data.policy.strict_counterpart(),
                )
                .map(|result| result.map(|image| image.map(|image| image.curve().clone()))),
            _ => carrier.geometry.exact_rational_component(&self.data.policy),
        }
        .map_err(|cause| self.invalid(index, cause))?;
        match image {
            Classification::Decided(image) => Ok(image),
            Classification::Uncertain(reason) => Err(self.blocked(index, reason)),
        }
    }

    /// Retain every matching parameter correspondence in kernel order.
    /// Several components can cover one overlap. Reserve one slot per
    /// interval and check growth for extra maps. A raw interval uses
    /// rational image charts or the unchanged parallel source charts.
    /// Preserve the operand order, open ends and relative orientation.
    pub(super) fn analytic_component_overlaps(
        &self,
        pair: &RegionCarrierPair,
        components: &[BezierParameterComponentOverlap2],
        overlaps: &[RationalBezierIntersectionOverlap2],
        swapped: bool,
    ) -> ExactCurveResult<Vec<CurveIntersectionOverlap2>> {
        let mut retained = self.pair_workspace(pair, overlaps.len())?;
        for overlap in overlaps {
            let (first_range, second_range) = if swapped {
                (overlap.second_range(), overlap.first_range())
            } else {
                (overlap.first_range(), overlap.second_range())
            };
            let entry = |source| CurveIntersectionOverlap2 {
                first_span_index: 0,
                second_span_index: 0,
                first_range: CurveParameterRange2::from_bezier_range(first_range.clone()),
                second_range: CurveParameterRange2::from_bezier_range(second_range.clone()),
                orientation: overlap.orientation(),
                endpoint_inclusion: [overlap.includes_start(), overlap.includes_end()],
                parameter_correspondence: source,
            };
            let before = retained.len();
            for source in components
                .iter()
                .filter(|source| source.overlap() == overlap)
            {
                let map = CurveOverlapCorrespondence2::ParameterComponent {
                    source: source.clone(),
                    swapped,
                };
                self.require_pair_value(pair, storage::push(&mut retained, entry(map)))?;
            }
            if retained.len() != before {
                continue;
            }
            let first = self.overlap_rational_image(pair.first_carrier_index)?;
            let second = self.overlap_rational_image(pair.second_carrier_index)?;
            let (first, second) = match (first, second) {
                (Some(first), Some(second)) => (first, second),
                _ => {
                    // The analytic pair kernel emits raw overlaps only for
                    // source-image correspondences in unchanged source charts.
                    // Selected nonlinear image components carry their own map.
                    let (CurveSupport2::Parallel(first), CurveSupport2::Parallel(second)) = (
                        &self.data.carriers[pair.first_carrier_index].geometry,
                        &self.data.carriers[pair.second_carrier_index].geometry,
                    ) else {
                        return Err(self.blocked_pair(pair, UncertaintyReason::Unsupported));
                    };
                    (
                        first
                            .source()
                            .to_rational_bezier()
                            .map_err(|cause| self.invalid(pair.first_carrier_index, cause))?,
                        second
                            .source()
                            .to_rational_bezier()
                            .map_err(|cause| self.invalid(pair.second_carrier_index, cause))?,
                    )
                }
            };
            let source = CurveOverlapCorrespondence2::for_rational_ranges(
                &first,
                &second,
                first_range,
                second_range,
                overlap.orientation(),
                &self.data.policy,
            );
            let map = self.require_pair_value(pair, source)?;
            self.require_pair_value(pair, storage::push(&mut retained, entry(map)))?;
        }
        Ok(retained)
    }

    /// Publishes the identity overlap of two carriers on one analytic
    /// parallel whose parameter ranges are nested.
    ///
    /// On an injective range, distinct parameters have distinct points, so a
    /// nested range meets the containing one exactly on itself, with no other
    /// contact. A binary Boolean's carriers are fragments of regularized,
    /// noncrossing operand boundaries and are therefore injective; other
    /// contexts need the containing carrier's certified injective image.
    /// This avoids saturating the identity component out of the parallel's
    /// self-intersection system. Partially overlapping ranges and unresolved
    /// geometric order decline. A refused comparison blocks the pair.
    pub(super) fn nested_same_parallel_overlap(
        &self,
        pair: &RegionCarrierPair,
    ) -> ExactCurveResult<Option<RationalBezierIntersectionOverlap2>> {
        let first = &self.data.carriers[pair.first_carrier_index];
        let second = &self.data.carriers[pair.second_carrier_index];
        let (Some(first_start), Some(first_end), Some(second_start), Some(second_end)) = (
            first.start.as_bezier_parameter(),
            first.end.as_bezier_parameter(),
            second.start.as_bezier_parameter(),
            second.end.as_bezier_parameter(),
        ) else {
            return Ok(None);
        };
        let strict = self.data.policy.strict_counterpart();
        let not_after = |left: &CurveParameter2, right: &CurveParameter2| {
            self.optional_carrier_predicate(
                pair,
                pair.first_carrier_index,
                left.cmp_by_refinement(right, &strict),
            )
            .map(|order| order.map(|order| order != std::cmp::Ordering::Greater))
        };
        let contains = |outer: &RegionCarrier, inner: &RegionCarrier| {
            Ok::<_, ExactCurveError>(
                not_after(&outer.start, &inner.start)? == Some(true)
                    && not_after(&inner.end, &outer.end)? == Some(true),
            )
        };
        let (outer, inner_start, inner_end) = if contains(first, second)? {
            (first, second_start, second_end)
        } else if contains(second, first)? {
            (second, first_start, first_end)
        } else {
            return Ok(None);
        };
        let structurally_injective =
            self.data.regularization_fill_rule.is_none() && first.operand != second.operand;
        if !structurally_injective && !carrier_has_certified_injective_image(outer, &strict)? {
            return Ok(None);
        }
        Ok(Some(
            RationalBezierIntersectionOverlap2::from_certified_parameters(
                inner_start.clone(),
                inner_end.clone(),
                inner_start.clone(),
                inner_end.clone(),
                CurveOverlapOrientation2::Same,
                [true, true],
            ),
        ))
    }

    /// Keep geometric blockers in discovery order for reporting and splitting.
    /// A work or storage refusal anywhere in the pair must reach both consumers
    /// before either clips a contact or selects an earlier geometric blocker.
    pub(super) fn pair_result(
        &self,
        pair: &RegionCarrierPair,
    ) -> ExactCurveResult<RegionPairResult> {
        let result = self.discover_pair(pair)?;
        self.require_pair_value(pair, Classification::Decided(()))?;
        for blocker in &result.blockers {
            self.pair_classification::<()>(
                pair,
                Classification::Uncertain(blocker.topology_reason()),
            )?;
        }
        Ok(result)
    }

    /// Dispatch a candidate carrier pair to its prepared intersection context.
    /// Reserve storage for contacts, overlap correspondences and raw blockers
    /// before handing them to clipping. A refused list blocks the ordered pair.
    /// Individual kernels and shared records can require separate storage.
    /// An authored loop can already own an endpoint, so an empty contact list
    /// can mean no additional cut is needed.
    fn discover_pair(&self, pair: &RegionCarrierPair) -> ExactCurveResult<RegionPairResult> {
        #[cfg(test)]
        if let Some(blockers) = certified_successor_tests::INJECTED_PAIR_BLOCKERS.take() {
            return Ok(RegionPairResult {
                blockers,
                ..RegionPairResult::empty()
            });
        }
        let first = &self.data.carriers[pair.first_carrier_index];
        let second = &self.data.carriers[pair.second_carrier_index];
        match &pair.context {
            RegionCarrierPairContext::Common(context) => {
                let result = context.result_view()?;
                let contacts = self.pair_values(
                    pair,
                    result
                        .contacts()
                        .iter()
                        .map(RegionPairContactEvidence::from_intersection),
                )?;
                let overlaps = self.pair_values(pair, result.overlaps().iter().cloned())?;
                let component = !result.parameter_components().is_empty();
                let mut blockers =
                    self.pair_workspace(pair, result.blockers().len() + usize::from(component))?;
                blockers.extend(
                    result
                        .blockers()
                        .iter()
                        .cloned()
                        .map(RegionPairBlocker::Common),
                );
                if component {
                    blockers.push(RegionPairBlocker::PointImageParameterComponent);
                }
                Ok(RegionPairResult {
                    contacts,
                    overlaps,
                    blockers,
                })
            }
            RegionCarrierPairContext::ParallelRational { parallel_is_first } => {
                let (parallel_carrier, parallel, parallel_index, curve) = if *parallel_is_first {
                    (
                        first,
                        first.geometry.parallel(),
                        pair.first_carrier_index,
                        second.geometry.bezier(),
                    )
                } else {
                    (
                        second,
                        second.geometry.parallel(),
                        pair.second_carrier_index,
                        first.geometry.bezier(),
                    )
                };
                let regular_range = CurveParameterRange2::new_validated(
                    parallel_carrier.start.clone(),
                    parallel_carrier.end.clone(),
                );
                if let Some(result) = self.affine_parallel_native_pair_result(
                    pair,
                    parallel,
                    parallel_index,
                    curve,
                    *parallel_is_first,
                    &regular_range,
                )? {
                    return Ok(result);
                }
                // Circle incidence proves source regularity on this range.
                // Retained endpoint storage is not a singularity certificate:
                // ordinary selected cuts use the same conic inverse, while
                // source-cusp limits continue through the regularized kernel.
                let curve_index = if *parallel_is_first {
                    pair.second_carrier_index
                } else {
                    pair.first_carrier_index
                };
                let arc = self.parallel_arc_pair_result(
                    parallel,
                    &regular_range,
                    curve,
                    *parallel_is_first,
                );
                if let Some(result) = self
                    .optional_carrier_predicate(pair, curve_index, arc)?
                    .flatten()
                {
                    return Ok(result);
                }
                let line = self.parallel_line_pair_result(
                    pair,
                    parallel,
                    parallel_index,
                    curve,
                    *parallel_is_first,
                    Some(&regular_range),
                )?;
                if let Some(result) = self.optional_pair_decision(pair, line)?.flatten() {
                    return Ok(result);
                }
                let rational = RationalBezier2::try_from_subcurve(curve)
                    .map_err(|cause| self.invalid(curve_index, cause))?;
                let intersections = parallel.intersections_on_regular_range(
                    &rational,
                    &regular_range,
                    &self.data.policy,
                );
                let result = match intersections
                    .map_err(|cause| self.invalid(pair.first_carrier_index, cause))?
                {
                    Classification::Decided(result) => result,
                    Classification::Uncertain(reason) => {
                        return self.uncertain_pair(pair, reason);
                    }
                };
                let contacts = self.pair_values(
                    pair,
                    result.contacts().iter().map(|contact| {
                        let (first_parameter, second_parameter, tangent_cross_sign) =
                            if *parallel_is_first {
                                (
                                    contact.parallel_parameter().clone(),
                                    contact.other_parameter().clone(),
                                    contact.tangent_cross_sign(),
                                )
                            } else {
                                (
                                    contact.other_parameter().clone(),
                                    contact.parallel_parameter().clone(),
                                    contact.tangent_cross_sign().map(|sign| match sign {
                                        RealSign::Positive => RealSign::Negative,
                                        RealSign::Negative => RealSign::Positive,
                                        RealSign::Zero => RealSign::Zero,
                                    }),
                                )
                            };
                        RegionPairContactEvidence::direct_bezier(
                            first_parameter,
                            second_parameter,
                            Some(contact.point().clone()),
                            contact.is_certified_transverse(),
                            tangent_cross_sign,
                        )
                    }),
                )?;
                let overlaps = self.analytic_component_overlaps(
                    pair,
                    result.component_overlaps(),
                    result.overlaps(),
                    !*parallel_is_first,
                )?;
                let blockers = self.parallel_blockers(
                    pair,
                    !result.parameter_components().is_empty(),
                    !result.is_complete(),
                )?;
                Ok(RegionPairResult {
                    contacts,
                    overlaps,
                    blockers,
                })
            }
            RegionCarrierPairContext::ParallelPair
            | RegionCarrierPairContext::ParallelSameImage => {
                if self.parallel_pair_is_coordinate_disjoint(pair)?
                    || self.adjacent_parallel_pair_is_endpoint_only(pair)?
                {
                    // A shared strictly monotone coordinate either separates
                    // the complete images or reduces them to one already
                    // seeded adjacent loop vertex.  Neither case needs a
                    // bivariate resultant.
                    return Ok(RegionPairResult {
                        contacts: Vec::new(),
                        overlaps: Vec::new(),
                        blockers: Vec::new(),
                    });
                }
                if matches!(pair.context, RegionCarrierPairContext::ParallelSameImage)
                    && let Some(overlap) = self.nested_same_parallel_overlap(pair)?
                {
                    return Ok(RegionPairResult {
                        contacts: Vec::new(),
                        overlaps: self.analytic_component_overlaps(pair, &[], &[overlap], false)?,
                        blockers: Vec::new(),
                    });
                }
                let parallel = first.geometry.parallel();
                // Identity saturation and residual self contacts share the pair kernel.
                let intersection = parallel.parallel_intersections_on_regular_ranges(
                    second.geometry.parallel(),
                    &first.range(),
                    &second.range(),
                    &self.data.policy,
                );
                let result = match intersection
                    .map_err(|cause| self.invalid(pair.first_carrier_index, cause))?
                {
                    Classification::Decided(result) => result,
                    Classification::Uncertain(reason) => {
                        return self.uncertain_pair(pair, reason);
                    }
                };
                let contacts = self.pair_values(
                    pair,
                    result.contacts().iter().map(|contact| {
                        RegionPairContactEvidence::direct(
                            contact.first_parameter().clone(),
                            contact.second_parameter().clone(),
                            None,
                            contact.is_certified_transverse(),
                            contact.tangent_cross_sign(),
                        )
                    }),
                )?;
                let overlaps = self.analytic_component_overlaps(
                    pair,
                    result.component_overlaps(),
                    result.overlaps(),
                    false,
                )?;
                let blockers = self.parallel_blockers(
                    pair,
                    !result.parameter_components().is_empty(),
                    !result.is_complete(),
                )?;
                Ok(RegionPairResult {
                    contacts,
                    overlaps,
                    blockers,
                })
            }
            RegionCarrierPairContext::CuspChord { cusp_is_first } => {
                {
                    let (cusp, cusp_index, chord, chord_index) = if *cusp_is_first {
                        (
                            first.geometry.circle(),
                            pair.first_carrier_index,
                            match &second.geometry {
                                CurveSupport2::Line(chord) => chord,
                                _ => unreachable!("cusp/chord dispatch retained its chord"),
                            },
                            pair.second_carrier_index,
                        )
                    } else {
                        (
                            second.geometry.circle(),
                            pair.second_carrier_index,
                            match &first.geometry {
                                CurveSupport2::Line(chord) => chord,
                                _ => unreachable!("chord/cusp dispatch retained its chord"),
                            },
                            pair.first_carrier_index,
                        )
                    };
                    let mut certified_chord_endpoint_incidence = None;
                    if let Some((first_at_start, second_at_start)) = self
                        .authored_carrier_shared_endpoints(
                            pair.first_carrier_index,
                            pair.second_carrier_index,
                        )
                    {
                        let cusp_at_start = if *cusp_is_first {
                            first_at_start
                        } else {
                            second_at_start
                        };
                        let retained = self.optional_carrier_predicate(
                            pair,
                            chord_index,
                            cusp.retained_authored_chord_tangency(
                                chord,
                                cusp_at_start,
                                &self.data.policy,
                            ),
                        )?;
                        let endpoint_only = retained == Some(true) || {
                            let proof = self.data.policy.strict_predicate_pass(|| {
                                cusp.certified_adjacent_chord_is_endpoint_only(
                                    chord,
                                    cusp_at_start,
                                    &self.data.policy,
                                )
                            });
                            #[cfg(test)]
                            let proof = certified_successor_tests::tangent_proof(proof);
                            self.optional_carrier_predicate(pair, chord_index, proof)? == Some(true)
                        };
                        if endpoint_only {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-circle-chord-pair",
                                if cusp.certified_tangent_endpoint(cusp_at_start)
                                    && !cusp.selected_chord_normal_contact_endpoint(cusp_at_start)
                                {
                                    "adjacent-authored-tangent"
                                } else {
                                    "authored-adjacent-endpoint-only"
                                },
                            );
                            return Ok(RegionPairResult::empty());
                        }
                        certified_chord_endpoint_incidence = Some(if *cusp_is_first {
                            second_at_start
                        } else {
                            first_at_start
                        });
                    }
                    if let Some((sibling_index, sibling_at_start, chord_at_start)) = self
                        .authored_supporting_circle_endpoint(
                            cusp_index,
                            chord_index,
                            |sibling, at_start| {
                                sibling.certified_tangent_endpoint(at_start)
                                    && !sibling.selected_chord_normal_contact_endpoint(at_start)
                            },
                        )
                        && certified_chord_endpoint_incidence
                            .is_none_or(|incident| incident == chord_at_start)
                    {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "algebraic-circle-chord-pair",
                            "supporting-circle-sibling-endpoint-tangent",
                        );
                        let sibling = self.data.carriers[sibling_index].geometry.circle();
                        let mapped = self.data.policy.strict_predicate_pass(|| {
                            cusp.parameter_of_shared_circle_endpoint(
                                sibling,
                                sibling_at_start,
                                &self.data.policy,
                            )
                        });
                        match self.optional_carrier_predicate(pair, cusp_index, mapped)? {
                            Some(None) => return Ok(RegionPairResult::empty()),
                            Some(Some(cusp_parameter)) => {
                                let (chord_parameter, point) = if chord_at_start {
                                    (chord.start_parameter(), chord.start().clone())
                                } else {
                                    (chord.end_parameter(), chord.end().clone())
                                };
                                return self.retained_cusp_chord_pair_result(
                                    cusp,
                                    chord,
                                    pair,
                                    *cusp_is_first,
                                    std::iter::once(
                                        BezierAlgebraicCuspSemicircleRetainedChordContact2 {
                                            cusp_parameter,
                                            chord_parameter,
                                            point,
                                            tangent_cross_sign: RealSign::Zero,
                                        },
                                    ),
                                );
                            }
                            None => {}
                        }
                        // A failed chart comparison does not erase the exact
                        // full-circle incidence or prove absence of a contact.
                        certified_chord_endpoint_incidence = Some(chord_at_start);
                    }
                    if certified_chord_endpoint_incidence.is_none()
                        && let Some(Some(contact)) = self.optional_carrier_predicate(
                            pair,
                            chord_index,
                            cusp.certified_chord_endpoint_contact(chord, &self.data.policy),
                        )?
                    {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "algebraic-circle-chord-pair",
                            "retained-nonadjacent-endpoint-contact",
                        );
                        return self.retained_cusp_chord_pair_result(
                            cusp,
                            chord,
                            pair,
                            *cusp_is_first,
                            std::iter::once(contact),
                        );
                    }
                    if let Some(result) = self.cross_operand_tangent_support_contact(
                        pair,
                        cusp,
                        cusp_index,
                        chord,
                        chord_index,
                        *cusp_is_first,
                    )? {
                        return Ok(result);
                    }
                    // Refined bounds are only a rejection accelerator. Keep
                    // their proof budget small and fall through to the exact
                    // circle/chord kernel when the boxes continue to overlap;
                    // policy-terminal refinement belongs in predicates that
                    // can decide the result, not in broad phase replay.
                    for refinement_steps in [0, 2] {
                        let circle_bounds = self.optional_carrier_predicate(
                            pair,
                            cusp_index,
                            cusp.semicircle()
                                .conservative_bounds_refined(refinement_steps, &self.data.policy),
                        )?;
                        let chord_bounds = self.optional_carrier_predicate(
                            pair,
                            chord_index,
                            chord.conservative_bounds_refined(refinement_steps, &self.data.policy),
                        )?;
                        let (Some(circle_bounds), Some(chord_bounds)) =
                            (circle_bounds, chord_bounds)
                        else {
                            continue;
                        };
                        if self.optional_pair_decision(
                            pair,
                            circle_bounds.overlaps_with_policy(&chord_bounds, &self.data.policy),
                        )? == Some(false)
                        {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-circle-chord-pair",
                                "refined-bounds-disjoint",
                            );
                            return Ok(RegionPairResult::empty());
                        }
                    }
                    let intersections = match certified_chord_endpoint_incidence {
                        Some(chord_at_start) => cusp
                            .semicircle()
                            .chord_intersections_with_certified_endpoint_incidence(
                                chord,
                                chord_at_start,
                                &self.data.policy,
                            ),
                        None => cusp
                            .semicircle()
                            .chord_intersections(chord, &self.data.policy),
                    }
                    .map_err(|cause| self.invalid(chord_index, cause))?;
                    let intersections = match intersections {
                        Classification::Decided(intersections) => intersections,
                        Classification::Uncertain(reason) => {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-circle-chord-pair",
                                match reason {
                                    UncertaintyReason::StorageUnavailable => {
                                        "kernel-storage-unavailable"
                                    }
                                    UncertaintyReason::BudgetExhausted => "kernel-budget-exhausted",
                                    UncertaintyReason::Unsupported => "kernel-unsupported",
                                    UncertaintyReason::Predicate => "kernel-predicate",
                                    UncertaintyReason::Ordering => "kernel-ordering",
                                    UncertaintyReason::RealSign => "kernel-real-sign",
                                    UncertaintyReason::Boundary => "kernel-boundary",
                                },
                            );
                            #[cfg(feature = "dispatch-trace")]
                            if reason == UncertaintyReason::Unsupported {
                                hyperreal::dispatch_trace::record(
                                    "hypercurve",
                                    "algebraic-circle-chord-kernel-blocker",
                                    if chord.exact_line().is_some() {
                                        "exact-line"
                                    } else if chord.certified_unit_tangent().is_some() {
                                        "certified-tangent"
                                    } else {
                                        "general-retained"
                                    },
                                );
                            }
                            return self.uncertain_pair(pair, reason);
                        }
                    };
                    let mut contacts = intersections;
                    if contacts.is_empty() {
                        return Ok(RegionPairResult::empty());
                    }
                    if let Some(chord_at_start) = certified_chord_endpoint_incidence {
                        // Boundary-loop seeding already owns this exact
                        // adjacent vertex. The circle/chord solve was still
                        // required because a line through one circle point can
                        // have a second finite contact; discard only the
                        // structurally identified endpoint and retain every
                        // other root.
                        contacts.retain(|contact| {
                            !contact
                                .chord_parameter
                                .is_endpoint_of(chord, chord_at_start)
                        });
                        if contacts.is_empty() {
                            return Ok(RegionPairResult::empty());
                        }
                    }
                    self.retained_cusp_chord_pair_result(
                        cusp,
                        chord,
                        pair,
                        *cusp_is_first,
                        contacts.into_iter(),
                    )
                }
            }
            RegionCarrierPairContext::AlgebraicChordPair { endpoint_contact } => {
                {
                    let (chord, chord_index, other, other_index) =
                        match (&first.geometry, &second.geometry) {
                            (CurveSupport2::Line(chord), other) => (
                                chord,
                                pair.first_carrier_index,
                                other,
                                pair.second_carrier_index,
                            ),
                            (other, CurveSupport2::Line(chord)) => (
                                chord,
                                pair.second_carrier_index,
                                other,
                                pair.first_carrier_index,
                            ),
                            _ => unreachable!("an algebraic-chord pair retains one chord"),
                        };
                    if let Some(contact) = endpoint_contact
                        && let CurveSupport2::Bezier(curve) = other
                    {
                        let parameter = if chord_index == pair.first_carrier_index {
                            &contact.second_parameter
                        } else {
                            &contact.first_parameter
                        };
                        let rational = RationalBezier2::try_from_subcurve(curve)
                            .map_err(|cause| self.invalid(other_index, cause))?;
                        if let Some(mut result) = self.algebraic_chord_rational_pair_result(
                            pair,
                            chord,
                            chord_index,
                            &rational,
                            None,
                            Some(parameter),
                        )? {
                            let appended =
                                crate::storage::push(&mut result.contacts, (**contact).clone());
                            if let Classification::Uncertain(reason) =
                                crate::policy::classification_after_work(appended)
                            {
                                return Err(self.blocked_pair(pair, reason));
                            }
                            return Ok(result);
                        }
                    }
                    // Every retained-chord pairing below already owns a
                    // complete finite-domain kernel. Refining composite
                    // endpoints into an optional AABB duplicates those exact
                    // predicates and can expand a large shared scalar DAG
                    // before the authoritative carrier relation is consulted.
                    if let CurveSupport2::Line(other_chord) = other {
                        if self.authored_carriers_are_adjacent(pair) {
                            for (support, candidate) in [(chord, other_chord), (other_chord, chord)]
                            {
                                if support.certified_unit_tangent().is_none() {
                                    continue;
                                }
                                for endpoint in [candidate.start(), candidate.end()] {
                                    if matches!(
                                        self.optional_pair_decision(
                                            pair,
                                            support.certified_tangent_side(
                                                endpoint,
                                                &self.data.policy
                                            )
                                        )?,
                                        Some(
                                            crate::classify::LineSide::Left
                                                | crate::classify::LineSide::Right
                                        )
                                    ) {
                                        // One endpoint off the retained line
                                        // proves the adjacent supports are
                                        // noncollinear. Their sole support
                                        // intersection is the authored vertex.
                                        #[cfg(feature = "dispatch-trace")]
                                        hyperreal::dispatch_trace::record(
                                            "hypercurve",
                                            "algebraic-chord-pair",
                                            "adjacent-certified-tangent-complete",
                                        );
                                        return Ok(RegionPairResult::empty());
                                    }
                                }
                            }
                        }
                        if self.authored_carriers_are_adjacent(pair)
                            && let (Some(first_tangent), Some(second_tangent)) = (
                                chord.certified_unit_tangent(),
                                other_chord.certified_unit_tangent(),
                            )
                        {
                            let tangent_cross = &first_tangent.0 * &second_tangent.1
                                - &first_tangent.1 * &second_tangent.0;
                            if matches!(
                                self.optional_pair_decision(
                                    pair,
                                    crate::classify::classified_real_sign(
                                        &tangent_cross,
                                        &self.data.policy
                                    )
                                )?,
                                Some(RealSign::Positive | RealSign::Negative)
                            ) {
                                // Nonparallel straight supports meet exactly
                                // once. Authored adjacency already owns that
                                // endpoint, so there is no additional contact
                                // or overlap to add to the arrangement.
                                #[cfg(feature = "dispatch-trace")]
                                hyperreal::dispatch_trace::record(
                                    "hypercurve",
                                    "algebraic-chord-pair",
                                    "adjacent-certified-nonparallel-complete",
                                );
                                return Ok(RegionPairResult::empty());
                            }
                        }
                        if self.authored_carriers_are_adjacent(pair) {
                            for (index, axis_chord, candidate) in [
                                (chord_index, chord, other_chord),
                                (other_index, other_chord, chord),
                            ] {
                                if self.axis_supports_differ(pair, index, axis_chord, candidate)? {
                                    #[cfg(feature = "dispatch-trace")]
                                    hyperreal::dispatch_trace::record(
                                        "hypercurve",
                                        "algebraic-chord-pair",
                                        "adjacent-axis-noncollinear-complete",
                                    );
                                    return Ok(RegionPairResult::empty());
                                }
                            }
                        }
                        let strictly_one_sided =
                            |index, candidate: &crate::BezierAlgebraicChord2, line: LineSeg2| {
                                self.optional_carrier_predicate(
                                    pair,
                                    index,
                                    self.data.policy.strict_predicate_pass(|| {
                                        candidate.is_strictly_one_sided_of_exact_line(
                                            &line,
                                            &self.data.policy,
                                        )
                                    }),
                                )
                            };
                        let disjoint = if let Some(line) = other_chord.exact_line() {
                            strictly_one_sided(chord_index, chord, line)?
                        } else if let Some(line) = chord.exact_line() {
                            strictly_one_sided(other_index, other_chord, line)?
                        } else {
                            None
                        };
                        if disjoint == Some(true) {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-chord-pair",
                                "exact-line-one-sided",
                            );
                            return Ok(RegionPairResult::empty());
                        }
                        let relation = self.pair_predicate_input(
                            chord_index,
                            chord.chord_intersections(other_chord, &self.data.policy),
                        )?;
                        let mut contacts = Vec::new();
                        let mut overlaps = Vec::new();
                        match self.pair_classification(pair, relation)? {
                            Classification::Uncertain(reason) => {
                                return self.uncertain_pair(pair, reason);
                            }
                            Classification::Decided(
                                BezierAlgebraicChordPairIntersection2::Disjoint,
                            ) => {}
                            Classification::Decided(
                                BezierAlgebraicChordPairIntersection2::Contact(contact),
                            ) => {
                                contacts = self.pair_workspace(pair, 1)?;
                                contacts.push(RegionPairContactEvidence::direct(
                                    CurveParameter2::from_algebraic_chord(
                                        contact.first_parameter().clone(),
                                    ),
                                    CurveParameter2::from_algebraic_chord(
                                        contact.second_parameter().clone(),
                                    ),
                                    Some(contact.point().clone()),
                                    contact.tangent_cross_sign() != RealSign::Zero,
                                    Some(contact.tangent_cross_sign()),
                                ));
                            }
                            Classification::Decided(
                                BezierAlgebraicChordPairIntersection2::Overlap(overlap),
                            ) => {
                                overlaps = self.pair_workspace(pair, 1)?;
                                let [first_start, first_end] = overlap.first_range();
                                let [second_start, second_end] = overlap.second_range();
                                let first_range = CurveParameterRange2::new_validated(
                                    CurveParameter2::from_algebraic_chord(first_start.clone()),
                                    CurveParameter2::from_algebraic_chord(first_end.clone()),
                                );
                                let second_range = CurveParameterRange2::new_validated(
                                    CurveParameter2::from_algebraic_chord(second_start.clone()),
                                    CurveParameter2::from_algebraic_chord(second_end.clone()),
                                );
                                overlaps.push(CurveIntersectionOverlap2 {
                                    first_span_index: 0,
                                    second_span_index: 0,
                                    endpoint_inclusion: [true, true],
                                    parameter_correspondence: CurveOverlapCorrespondence2::Chords {
                                        first: chord.clone(),
                                        second: other_chord.clone(),
                                        first_range: first_range.clone(),
                                        second_range: second_range.clone(),
                                    },
                                    first_range,
                                    second_range,
                                    orientation: overlap.orientation(),
                                });
                            }
                        }
                        if self.authored_carriers_are_adjacent(pair) && overlaps.is_empty() {
                            // Adjacent straight chords have only their already
                            // seeded authored endpoint in common unless they
                            // overlap positively, which remains arrangement
                            // evidence.
                            contacts.clear();
                        }
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "algebraic-chord-pair",
                            if overlaps.is_empty() {
                                "chord-contact-complete"
                            } else {
                                "chord-overlap-complete"
                            },
                        );
                        return Ok(RegionPairResult {
                            contacts,
                            overlaps,
                            blockers: Vec::new(),
                        });
                    }
                    if let CurveSupport2::Bezier(curve) = other {
                        let other_carrier = &self.data.carriers[other_index];
                        let chord_carrier = &self.data.carriers[chord_index];
                        let authored_adjacent = self.authored_carriers_are_adjacent(pair);
                        let chord_precedes_other = authored_adjacent.then(|| {
                            let boundary = match chord_carrier.operand {
                                CurveRegionBooleanOperand2::First => self.data.first,
                                CurveRegionBooleanOperand2::Second => self.data.second,
                            }
                            .boundary_loops()
                            .get(chord_carrier.loop_index)
                            .expect("an admitted carrier retains its authored loop");
                            chord_carrier.fragment_index.checked_add(1)
                                == Some(other_carrier.fragment_index)
                                || (chord_carrier.fragment_index.checked_add(1)
                                    == Some(boundary.fragments().len())
                                    && other_carrier.fragment_index == 0)
                        });
                        let has_line_image = || {
                            self.optional_carrier_predicate(
                                pair,
                                other_index,
                                subcurve_strict_line_fit(curve),
                            )
                            .map(|fit| matches!(fit, Some(BezierLineImageFitRelation::Fit(_))))
                        };
                        if has_line_image()?
                            && let (Some(start), Some(end)) = (
                                self.pair_endpoint(pair, other_carrier, &other_carrier.start)?,
                                self.pair_endpoint(pair, other_carrier, &other_carrier.end)?,
                            )
                            && let Ok(line) = LineSeg2::try_new(start, end)
                            && self.optional_carrier_predicate(
                                pair,
                                other_index,
                                chord.is_strictly_one_sided_of_exact_line(&line, &self.data.policy),
                            )? == Some(true)
                        {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-chord-pair",
                                "exact-line-one-sided",
                            );
                            return Ok(RegionPairResult::empty());
                        }
                        if authored_adjacent
                            && carrier_has_certified_injective_image(
                                other_carrier,
                                &self.data.policy,
                            )?
                            && has_line_image()?
                            && let (Some(start), Some(end)) = (
                                self.pair_endpoint(pair, other_carrier, &other_carrier.start)?,
                                self.pair_endpoint(pair, other_carrier, &other_carrier.end)?,
                            )
                            && let Ok(line) = LineSeg2::try_new(start, end)
                        {
                            if let (Some(Some(chord_direction)), Some(line_direction)) = (
                                self.optional_carrier_predicate(
                                    pair,
                                    chord_index,
                                    chord.axis_direction(&self.data.policy),
                                )?,
                                exact_axis_aligned_line_direction(&line),
                            ) && chord_direction.axis() != line_direction.axis()
                            {
                                #[cfg(feature = "dispatch-trace")]
                                hyperreal::dispatch_trace::record(
                                    "hypercurve",
                                    "algebraic-chord-pair",
                                    "adjacent-perpendicular-line-complete",
                                );
                                return Ok(RegionPairResult::empty());
                            }
                            if self.chord_line_noncollinearity(pair, chord, &line, other_index)?
                                == Some(true)
                            {
                                #[cfg(feature = "dispatch-trace")]
                                hyperreal::dispatch_trace::record(
                                    "hypercurve",
                                    "algebraic-chord-pair",
                                    "adjacent-exact-line-complete",
                                );
                                return Ok(RegionPairResult::empty());
                            }
                        }
                        if let Some(result) = self.algebraic_chord_linear_bezier_pair_result(
                            pair,
                            chord,
                            chord_index,
                            curve,
                            other_index,
                        )? {
                            return Ok(result);
                        }
                        if let Some((_, circle)) = retained_circular_support(curve)
                            && self.optional_carrier_predicate(
                                pair,
                                other_index,
                                chord.certifiably_disjoint_from_circle_bounds(
                                    &circle.center,
                                    &circle.radius_squared,
                                    &self.data.policy,
                                ),
                            )? == Some(true)
                        {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-chord-pair",
                                "retained-circle-bounds-disjoint",
                            );
                            return Ok(RegionPairResult::empty());
                        }
                        if let Some(chord_precedes_other) = chord_precedes_other
                            && self.optional_carrier_predicate(
                                pair,
                                other_index,
                                adjacent_axis_algebraic_chord_circular_curve_is_endpoint_only(
                                    chord,
                                    chord_carrier,
                                    curve,
                                    other_carrier,
                                    chord_precedes_other,
                                    &self.data.policy,
                                ),
                            )? == Some(true)
                        {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-chord-pair",
                                "adjacent-circular-endpoint-only",
                            );
                            return Ok(RegionPairResult::empty());
                        }
                        let rational = RationalBezier2::try_from_subcurve(curve)
                            .map_err(|cause| self.invalid(other_index, cause))?;
                        // This optional adjacency shortcut must not consume
                        // approximation before the common exact pair kernel.
                        if let Some(result) = self.data.policy.strict_predicate_pass(|| {
                            self.algebraic_chord_shared_image_endpoint_pair_result(
                                pair,
                                chord,
                                chord_index,
                                &rational,
                                other_index,
                            )
                        })? {
                            return Ok(result);
                        }
                        if self.optional_carrier_predicate(
                            pair,
                            other_index,
                            chord.rational_control_hull_is_strictly_one_sided(
                                &rational,
                                &other_carrier.range(),
                                &self.data.policy,
                            ),
                        )? == Some(true)
                        {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "algebraic-chord-pair",
                                "rational-control-hull-one-sided",
                            );
                            return Ok(RegionPairResult::empty());
                        }
                        let shared_source_parameter =
                            if let Some(chord_precedes_other) = chord_precedes_other {
                                let shared_parameter = if chord_precedes_other {
                                    carrier_traversal_start(other_carrier)
                                } else {
                                    carrier_traversal_end(other_carrier)
                                };
                                Some(shared_parameter)
                            } else {
                                None
                            };
                        if let Some(result) = self.algebraic_chord_rational_pair_result(
                            pair,
                            chord,
                            chord_index,
                            &rational,
                            None,
                            shared_source_parameter,
                        )? {
                            return Ok(result);
                        }
                    }
                    if let CurveSupport2::Parallel(parallel) = other {
                        return self.algebraic_chord_parallel_pair_result(
                            pair,
                            chord,
                            chord_index,
                            parallel,
                            other_index,
                        );
                    }
                }
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-pair",
                    "unsupported",
                );
                self.uncertain_pair(pair, UncertaintyReason::Unsupported)
            }
            RegionCarrierPairContext::CuspRational { cusp_is_first } => {
                let (cusp, curve, curve_carrier, curve_index) = if *cusp_is_first {
                    (
                        first.geometry.circle(),
                        second.geometry.bezier(),
                        second,
                        pair.second_carrier_index,
                    )
                } else {
                    (
                        second.geometry.circle(),
                        first.geometry.bezier(),
                        first,
                        pair.first_carrier_index,
                    )
                };
                let cusp_index = if *cusp_is_first {
                    pair.first_carrier_index
                } else {
                    pair.second_carrier_index
                };
                if let Some(bounds) = self
                    .optional_pair_decision(pair, curve_carrier.coarse_bounds(&self.data.policy))?
                    && self.optional_carrier_predicate(
                        pair,
                        cusp_index,
                        cusp.semicircle()
                            .certifiably_disjoint_from_bounds(bounds, &self.data.policy),
                    )? == Some(true)
                {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-circle-rational-pair",
                        "bounds-disjoint",
                    );
                    return Ok(RegionPairResult::empty());
                }
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-circle-rational-pair",
                    match (
                        self.authored_carriers_are_adjacent(pair),
                        matches!(
                            self.optional_carrier_predicate(
                                pair,
                                curve_index,
                                subcurve_strict_line_fit(curve)
                            )?,
                            Some(BezierLineImageFitRelation::Fit(_))
                        ),
                        retained_circular_support(curve).is_some(),
                    ) {
                        (true, true, _) => "adjacent-line",
                        (true, false, true) => "adjacent-circle",
                        (true, false, false) => "adjacent-general",
                        (false, true, _) => "nonadjacent-line",
                        (false, false, true) => "nonadjacent-circle",
                        (false, false, false) => "nonadjacent-general",
                    },
                );
                let rational = RationalBezier2::try_from_subcurve(curve)
                    .map_err(|cause| self.invalid(curve_index, cause))?;
                if let Some((sibling_index, sibling_at_start, curve_at_start)) =
                    self.authored_supporting_circle_endpoint(cusp_index, curve_index, |_, _| true)
                    && cusp
                        .semicircle()
                        .certifies_unique_rational_circle_contact(
                            &rational,
                            self.data.carriers[sibling_index]
                                .geometry
                                .circle()
                                .certified_tangent_endpoint(sibling_at_start),
                            &self.data.policy,
                        )
                        .map_err(|cause| self.invalid(curve_index, cause))?
                {
                    // Distinct tangent supporting circles share exactly one
                    // point. Boundary connectivity owns its parameter on an
                    // adjacent chart of this complete circle. Reuse that
                    // identity and transport it to the consumed half chart.
                    if sibling_index == cusp_index {
                        return Ok(RegionPairResult::empty());
                    }
                    let sibling = self.data.carriers[sibling_index].geometry.circle();
                    let mapped = self.data.policy.strict_predicate_pass(|| {
                        cusp.parameter_of_shared_circle_endpoint(
                            sibling,
                            sibling_at_start,
                            &self.data.policy,
                        )
                    });
                    match self.optional_carrier_predicate(pair, cusp_index, mapped)? {
                        Some(None) => return Ok(RegionPairResult::empty()),
                        Some(Some(parameter)) => {
                            let point = self
                                .optional_carrier_predicate(
                                    pair,
                                    cusp_index,
                                    sibling.endpoint_point_evidence(
                                        sibling_at_start,
                                        &self.data.policy,
                                    ),
                                )?
                                .flatten();
                            let circle_parameter = CurveParameter2::from_algebraic_cusp(parameter);
                            let curve_parameter = if curve_at_start {
                                carrier_traversal_start(curve_carrier)
                            } else {
                                carrier_traversal_end(curve_carrier)
                            }
                            .clone();
                            let (first_parameter, second_parameter) = if *cusp_is_first {
                                (circle_parameter, curve_parameter)
                            } else {
                                (curve_parameter, circle_parameter)
                            };
                            return Ok(RegionPairResult {
                                contacts: self.pair_values(
                                    pair,
                                    [RegionPairContactEvidence::direct(
                                        first_parameter,
                                        second_parameter,
                                        point,
                                        false,
                                        Some(RealSign::Zero),
                                    )],
                                )?,
                                overlaps: Vec::new(),
                                blockers: Vec::new(),
                            });
                        }
                        None => {}
                    }
                }
                self.algebraic_cusp_rational_pair_result(pair, cusp, &rational, *cusp_is_first)
            }
            RegionCarrierPairContext::CuspParallel { cusp_is_first } => {
                let (cusp, parallel, parallel_carrier, parallel_index) = if *cusp_is_first {
                    (
                        first.geometry.circle(),
                        second.geometry.parallel(),
                        second,
                        pair.second_carrier_index,
                    )
                } else {
                    (
                        second.geometry.circle(),
                        first.geometry.parallel(),
                        first,
                        pair.first_carrier_index,
                    )
                };
                let parallel_range = CurveParameterRange2::new_validated(
                    parallel_carrier.start.clone(),
                    parallel_carrier.end.clone(),
                );
                let component = self.data.policy.bounded_exact_predicate_pass(|| {
                    parallel.exact_rational_parallel_component_on_regular_range(
                        &parallel_range,
                        &self.data.policy,
                    )
                });
                if let Some(Some(component)) =
                    self.optional_carrier_predicate(pair, parallel_index, component)?
                    // Exact affine lines are owned by the shared lower
                    // circle/parallel kernel, which delegates to the same
                    // circle/chord authority used by fillets and offsets.
                    && component.curve().exact_linear_parameterization_line().is_none()
                {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-circle-parallel-pair",
                        "strict-rational-component",
                    );
                    let result = self.algebraic_cusp_rational_pair_result(
                        pair,
                        cusp,
                        component.curve(),
                        *cusp_is_first,
                    )?;
                    if result.blockers.is_empty() {
                        return Ok(result);
                    }
                    // The rationalized component is only a compact fast path.
                    // Recursive selected-circle frames retain a smaller exact
                    // circle/parallel authority that can decide the same
                    // finite range when global rational projection cannot.
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "algebraic-circle-parallel-pair",
                        "rational-component-fallback",
                    );
                }
                let intersections = match cusp
                    .semicircle()
                    .parallel_intersections(parallel, &parallel_range, None, &self.data.policy)
                    .map_err(|cause| self.invalid(pair.first_carrier_index, cause))?
                {
                    Classification::Decided(result) => result,
                    Classification::Uncertain(reason) => {
                        return self.uncertain_pair(pair, reason);
                    }
                };
                let (contacts, overlaps) = match intersections {
                    BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped { contacts, overlaps } => (contacts, overlaps),
                    BezierAlgebraicCuspSemicircleParallelIntersections2::RetainedContacts(
                        contacts,
                    ) => {
                        return self.retained_cusp_parallel_contacts_result(pair, contacts, *cusp_is_first);
                    }
                    BezierAlgebraicCuspSemicircleParallelIntersections2::SelectedFiber { contacts, overlaps } => {
                        return self.selected_fiber_cusp_result(pair, contacts, overlaps, *cusp_is_first);
                    }
                    BezierAlgebraicCuspSemicircleParallelIntersections2::CoincidentCircleComponent
                    | BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection => {
                        return self.uncertain_pair(pair, UncertaintyReason::Unsupported);
                    }
                };
                let parameter_map = if contacts
                    .iter()
                    .any(|contact| contact.retained_cusp_parameter().is_none())
                {
                    match cusp
                        .semicircle()
                        .parallel_parameter_map(parallel, &self.data.policy)
                        .map_err(|cause| self.invalid(pair.first_carrier_index, cause))?
                    {
                        Classification::Decided(map) => Some(map),
                        Classification::Uncertain(reason) => {
                            return self.uncertain_pair(pair, reason);
                        }
                    }
                } else {
                    None
                };
                let mut retained = self.pair_workspace(pair, contacts.len())?;
                for contact in contacts {
                    let cusp_parameter = contact.retained_cusp_parameter().unwrap_or_else(|| {
                        parameter_map
                            .as_ref()
                            .expect("an interior cusp/parallel contact retains its parameter map")
                            .contact_parameter(&contact)
                    });
                    let tangent_cross_sign = contact
                        .tangent_cross_sign
                        .map(|sign| orient_tangent_cross_sign(sign, *cusp_is_first));
                    let tangent_topology = if tangent_cross_sign == Some(RealSign::Zero) {
                        self.mapped_parallel_tangent_topology(
                            pair,
                            *cusp_is_first,
                            cusp.semicircle(),
                            parallel,
                            &contact,
                        )?
                    } else {
                        None
                    };
                    let (first_parameter, second_parameter) = if *cusp_is_first {
                        (
                            CurveParameter2::from_algebraic_cusp(cusp_parameter),
                            CurveParameter2::from(contact.parallel_parameter),
                        )
                    } else {
                        (
                            CurveParameter2::from(contact.parallel_parameter),
                            CurveParameter2::from_algebraic_cusp(cusp_parameter),
                        )
                    };
                    let evidence = RegionPairContactEvidence::direct(
                        first_parameter,
                        second_parameter,
                        None,
                        matches!(
                            tangent_cross_sign,
                            Some(RealSign::Positive | RealSign::Negative)
                        ),
                        tangent_cross_sign,
                    );
                    retained.push(match tangent_topology {
                        Some((dot, side)) => evidence.with_tangent_topology(dot, side),
                        None => evidence,
                    });
                }
                Ok(RegionPairResult {
                    contacts: retained,
                    overlaps: self.pair_values(
                        pair,
                        overlaps.into_iter().map(|source| {
                            circle_overlap_evidence(
                                CurveCircleOverlap2::Mapped(source),
                                *cusp_is_first,
                            )
                        }),
                    )?,
                    blockers: Vec::new(),
                })
            }
            RegionCarrierPairContext::CuspPair => {
                let first_cusp = first.geometry.circle();
                let second_cusp = second.geometry.circle();
                if let Some((first_at_start, second_at_start)) = self
                    .authored_carrier_shared_endpoints(
                        pair.first_carrier_index,
                        pair.second_carrier_index,
                    )
                    && (first_cusp.certified_tangent_endpoint(first_at_start)
                        || second_cusp.certified_tangent_endpoint(second_at_start))
                {
                    // The round/fillet constructor certifies tangency to its
                    // authored boundary neighbor before the carriers become
                    // independent arrangement entries. Loop seeding already
                    // owns their shared vertex, so there is no extra contact
                    // event to reconstruct.
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-cusp-pair",
                        "adjacent-certified-tangent",
                    );
                    return Ok(RegionPairResult::empty());
                }
                if let Some((first_parameter, second_parameter)) = self
                    .optional_carrier_predicate(
                        pair,
                        pair.first_carrier_index,
                        first_cusp
                            .unique_shared_tangent_endpoint_contact(second_cusp, &self.data.policy),
                    )?
                    .flatten()
                {
                    if self.authored_carriers_are_adjacent(pair) {
                        // Loop seeding already owns this exact vertex on both
                        // carrier domains. An authored tangent switch neither
                        // splits either injective carrier nor adds a second
                        // topology event, so replaying its mapped parameter
                        // range would duplicate the retained adjacency proof.
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "curve-region-cusp-pair",
                            "adjacent-retained-endpoint-tangency",
                        );
                        return Ok(RegionPairResult::empty());
                    }
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-cusp-pair",
                        "retained-endpoint-tangency",
                    );
                    return Ok(RegionPairResult {
                        contacts: self.pair_values(
                            pair,
                            [RegionPairContactEvidence::direct(
                                CurveParameter2::from_algebraic_cusp(first_parameter),
                                CurveParameter2::from_algebraic_cusp(second_parameter),
                                None,
                                false,
                                Some(RealSign::Zero),
                            )],
                        )?,
                        overlaps: Vec::new(),
                        blockers: Vec::new(),
                    });
                }
                let intersections = match self.pair_classification(
                    pair,
                    first_cusp
                        .semicircle()
                        .pair_intersections(second_cusp.semicircle(), &self.data.policy)
                        .map_err(|cause| self.invalid(pair.first_carrier_index, cause))?,
                )? {
                    Classification::Decided(result) => result,
                    Classification::Uncertain(reason) => {
                        return self.uncertain_pair(pair, reason);
                    }
                };
                let mut retained = Vec::new();
                let mut overlaps = Vec::new();
                match intersections {
                    BezierAlgebraicCuspSemicirclePairIntersections2::NoContacts => {}
                    BezierAlgebraicCuspSemicirclePairIntersections2::Contacts {
                        contacts,
                        parameter_map,
                    } => {
                        retained = self.pair_workspace(pair, contacts.len())?;
                        for contact in contacts {
                            let tangent_cross_sign = contact.tangent_cross_sign;
                            retained.push(RegionPairContactEvidence::direct(
                                CurveParameter2::from_algebraic_cusp(
                                    parameter_map.first_contact_parameter(&contact),
                                ),
                                CurveParameter2::from_algebraic_cusp(
                                    parameter_map.second_contact_parameter(&contact),
                                ),
                                None,
                                tangent_cross_sign != RealSign::Zero,
                                Some(tangent_cross_sign),
                            ));
                        }
                    }
                    BezierAlgebraicCuspSemicirclePairIntersections2::EndpointContacts(contacts) => {
                        retained = self.pair_workspace(pair, contacts.len())?;
                        for contact in contacts {
                            let first_parameter = contact
                                .first_location
                                .endpoint_parameter()
                                .expect("an endpoint contact names a first cusp endpoint");
                            let second_parameter = contact
                                .second_location
                                .endpoint_parameter()
                                .expect("an endpoint contact names a second cusp endpoint");
                            retained.push(RegionPairContactEvidence::direct(
                                CurveParameter2::from_algebraic_cusp(first_parameter),
                                CurveParameter2::from_algebraic_cusp(second_parameter),
                                None,
                                false,
                                Some(RealSign::Zero),
                            ));
                        }
                    }
                    BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(overlap) => {
                        overlaps = self.pair_workspace(pair, 1)?;
                        overlaps.push(CurveIntersectionOverlap2 {
                            first_span_index: 0,
                            second_span_index: 0,
                            endpoint_inclusion: [true, true],
                            parameter_correspondence: CurveOverlapCorrespondence2::Circle {
                                source: CurveCircleOverlap2::Pair(overlap.clone()),
                                swapped: false,
                            },
                            first_range: CurveParameterRange2::new_validated(
                                CurveParameter2::from_algebraic_cusp(
                                    overlap.first_start_parameter(),
                                ),
                                CurveParameter2::from_algebraic_cusp(overlap.first_end_parameter()),
                            ),
                            second_range: CurveParameterRange2::new_validated(
                                CurveParameter2::from_algebraic_cusp(
                                    overlap.second_start_parameter(),
                                ),
                                CurveParameter2::from_algebraic_cusp(
                                    overlap.second_end_parameter(),
                                ),
                            ),
                            orientation: overlap.orientation(),
                        });
                    }
                }
                Ok(RegionPairResult {
                    contacts: retained,
                    overlaps,
                    blockers: Vec::new(),
                })
            }
        }
    }

    /// Read one endpoint for a shortcut, attributing resource denial to both
    /// original operands even if only one point has been requested so far.
    fn pair_endpoint(
        &self,
        pair: &RegionCarrierPair,
        carrier: &RegionCarrier,
        parameter: &CurveParameter2,
    ) -> ExactCurveResult<Option<crate::Point2>> {
        Ok(self
            .optional_pair_decision(
                pair,
                exact_carrier_point(carrier, parameter, &self.data.policy),
            )?
            .flatten())
    }

    /// Require strict coordinate monotonicity on both retained parallel
    /// ranges in operand order. A geometric miss permits another axis,
    /// while a refused proof ends discovery for this pair.
    fn parallel_pair_has_injective_axis(
        &self,
        pair: &RegionCarrierPair,
        axis: Axis2,
    ) -> ExactCurveResult<bool> {
        for index in [pair.first_carrier_index, pair.second_carrier_index] {
            let carrier = &self.data.carriers[index];
            let CurveSupport2::Parallel(parallel) = &carrier.geometry else {
                return Ok(false);
            };
            if self.optional_pair_decision(
                pair,
                parallel.range_has_certified_injective_axis_on(
                    axis,
                    &carrier.range(),
                    &self.data.policy,
                ),
            )? != Some(true)
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Try to separate two retained parallels along a common strictly monotone coordinate.
    /// If their projected intervals touch, injectivity on that axis makes each extremum
    /// unique, so distinct endpoint points still prove disjointness. A false result
    /// leaves intersection discovery to the caller. A refused endpoint or axis blocks the pair.
    pub(super) fn parallel_pair_is_coordinate_disjoint(
        &self,
        pair: &RegionCarrierPair,
    ) -> ExactCurveResult<bool> {
        let first = &self.data.carriers[pair.first_carrier_index];
        let second = &self.data.carriers[pair.second_carrier_index];
        let (CurveSupport2::Parallel(_), CurveSupport2::Parallel(_)) =
            (&first.geometry, &second.geometry)
        else {
            return Ok(false);
        };
        let Some(first_start) = self.pair_endpoint(pair, first, carrier_traversal_start(first))?
        else {
            return Ok(false);
        };
        let Some(first_end) = self.pair_endpoint(pair, first, carrier_traversal_end(first))? else {
            return Ok(false);
        };
        let Some(second_start) =
            self.pair_endpoint(pair, second, carrier_traversal_start(second))?
        else {
            return Ok(false);
        };
        let Some(second_end) = self.pair_endpoint(pair, second, carrier_traversal_end(second))?
        else {
            return Ok(false);
        };

        for axis in [Axis2::X, Axis2::Y] {
            if !self.parallel_pair_has_injective_axis(pair, axis)? {
                continue;
            }
            let Some((first_minimum, first_maximum)) =
                ordered_axis_endpoint_points(&first_start, &first_end, axis, &self.data.policy)
            else {
                continue;
            };
            let Some((second_minimum, second_maximum)) =
                ordered_axis_endpoint_points(&second_start, &second_end, axis, &self.data.policy)
            else {
                continue;
            };
            for (lower_maximum, upper_minimum) in [
                (first_maximum, second_minimum),
                (second_maximum, first_minimum),
            ] {
                match compare_reals(
                    point_coordinate(lower_maximum, axis),
                    point_coordinate(upper_minimum, axis),
                    &self.data.policy,
                ) {
                    Some(Ordering::Less) => return Ok(true),
                    Some(Ordering::Equal)
                        if points_are_decided_distinct(
                            lower_maximum,
                            upper_minimum,
                            &self.data.policy,
                        ) =>
                    {
                        // Strict coordinate monotonicity makes this boundary
                        // value unique on each carrier.  Distinct endpoint
                        // points therefore exclude even a tangential contact.
                        return Ok(true);
                    }
                    Some(Ordering::Equal | Ordering::Greater) | None => {}
                }
            }
        }
        Ok(false)
    }

    /// Certify that adjacent parallel fragments in one loop meet only at their shared
    /// traversal endpoint. Their other endpoints must project to opposite sides on an axis
    /// that is injective on both ranges. Missing endpoints or ordering evidence decline
    /// this proof, including at the last-to-first seam. Endpoint and axis refusals block the pair.
    pub(super) fn adjacent_parallel_pair_is_endpoint_only(
        &self,
        pair: &RegionCarrierPair,
    ) -> ExactCurveResult<bool> {
        if pair.first_carrier_index == pair.second_carrier_index {
            return Ok(false);
        }
        let first = &self.data.carriers[pair.first_carrier_index];
        let second = &self.data.carriers[pair.second_carrier_index];
        if first.operand != second.operand || first.loop_index != second.loop_index {
            return Ok(false);
        }
        let (CurveSupport2::Parallel(_), CurveSupport2::Parallel(_)) =
            (&first.geometry, &second.geometry)
        else {
            return Ok(false);
        };
        let boundary = match first.operand {
            CurveRegionBooleanOperand2::First => self.data.first.boundary_loops(),
            CurveRegionBooleanOperand2::Second => self.data.second.boundary_loops(),
        }
        .get(first.loop_index);
        let Some(boundary) = boundary else {
            return Ok(false);
        };
        let fragment_count = boundary.fragments().len();
        let first_start = carrier_traversal_start(first);
        let first_end = carrier_traversal_end(first);
        let second_start = carrier_traversal_start(second);
        let second_end = carrier_traversal_end(second);
        let (first_other, first_shared, second_shared, second_other) =
            if first.fragment_index.checked_add(1) == Some(second.fragment_index) {
                (first_start, first_end, second_start, second_end)
            } else if first.fragment_index == 0
                && second.fragment_index.checked_add(1) == Some(fragment_count)
            {
                (first_end, first_start, second_end, second_start)
            } else {
                return Ok(false);
            };
        let Some(first_other) = self.pair_endpoint(pair, first, first_other)? else {
            return Ok(false);
        };
        let Some(first_shared) = self.pair_endpoint(pair, first, first_shared)? else {
            return Ok(false);
        };
        let Some(second_shared) = self.pair_endpoint(pair, second, second_shared)? else {
            return Ok(false);
        };
        let Some(second_other) = self.pair_endpoint(pair, second, second_other)? else {
            return Ok(false);
        };
        if compare_reals(first_shared.x(), second_shared.x(), &self.data.policy)
            != Some(Ordering::Equal)
            || compare_reals(first_shared.y(), second_shared.y(), &self.data.policy)
                != Some(Ordering::Equal)
        {
            return Ok(false);
        }

        for axis in [Axis2::X, Axis2::Y] {
            if !self.parallel_pair_has_injective_axis(pair, axis)? {
                continue;
            }
            let first_order = compare_reals(
                point_coordinate(&first_other, axis),
                point_coordinate(&first_shared, axis),
                &self.data.policy,
            );
            let second_order = compare_reals(
                point_coordinate(&second_other, axis),
                point_coordinate(&second_shared, axis),
                &self.data.policy,
            );
            if matches!(
                (first_order, second_order),
                (Some(Ordering::Less), Some(Ordering::Greater))
                    | (Some(Ordering::Greater), Some(Ordering::Less))
            ) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Keeps overlap endpoint incidence independent of the pair kernel's range
    /// ordering. The orientation relates the two underlying source charts.
    /// Orient the second clipped range so that corresponding endpoints follow the
    /// overlap's certified traversal relation. A collapsed range cannot witness
    /// a positive-length overlap.
    pub(super) fn paired_overlap_ranges(
        &self,
        pair: &RegionCarrierPair,
        orientation: CurveOverlapOrientation2,
        (first, second): (CurveParameterRange2, CurveParameterRange2),
    ) -> ExactCurveResult<(CurveParameterRange2, CurveParameterRange2)> {
        let first_direction = self.data.carriers[pair.first_carrier_index].compare_parameters(
            first.start(),
            first.end(),
            &self.data.policy,
        )?;
        let second_direction = self.data.carriers[pair.second_carrier_index].compare_parameters(
            second.start(),
            second.end(),
            &self.data.policy,
        )?;
        if first_direction == Ordering::Equal || second_direction == Ordering::Equal {
            return Err(self.invalid(pair.first_carrier_index, CurveError::DegenerateOverlapRange));
        }
        let corresponding = (first_direction == second_direction)
            == (orientation == CurveOverlapOrientation2::Same);
        let second = if corresponding {
            second
        } else {
            CurveParameterRange2::new_validated(second.end().clone(), second.start().clone())
        };
        Ok((first, second))
    }

    /// Clip an overlap to both finite carriers using the retained correspondence.
    /// Reuse contained ranges in their carrier charts. A disjoint range returns
    /// `None`. An undecided restriction retains the operand pair in its blocker.
    pub(super) fn clipped_overlap_ranges(
        &self,
        pair: &RegionCarrierPair,
        overlap: &CurveIntersectionOverlap2,
    ) -> ExactCurveResult<Option<(CurveParameterRange2, CurveParameterRange2)>> {
        let first_carrier = &self.data.carriers[pair.first_carrier_index];
        let second_carrier = &self.data.carriers[pair.second_carrier_index];
        let first_intersects =
            ranges_intersect(&overlap.first_range, first_carrier, &self.data.policy)?;
        let second_intersects =
            ranges_intersect(&overlap.second_range, second_carrier, &self.data.policy)?;
        if !first_intersects || !second_intersects {
            return Ok(None);
        }
        let same_parameter_domain = |first: &CurveParameter2, second: &CurveParameter2| {
            (first.as_bezier_parameter().is_some() && second.as_bezier_parameter().is_some())
                || (first.as_selected_fiber().is_some() && second.as_selected_fiber().is_some())
                || (first.as_recursive_projective().is_some()
                    && second.as_recursive_projective().is_some())
                || (first.is_algebraic_chord() && second.is_algebraic_chord())
                || (first.is_algebraic_cusp() && second.is_algebraic_cusp())
        };
        let range_uses_carrier_domain = |range: &CurveParameterRange2, carrier: &RegionCarrier| {
            same_parameter_domain(range.start(), &carrier.start)
                && same_parameter_domain(range.end(), &carrier.end)
        };
        if range_inside_carrier(&overlap.first_range, first_carrier, &self.data.policy)?
            && range_inside_carrier(&overlap.second_range, second_carrier, &self.data.policy)?
            && range_uses_carrier_domain(&overlap.first_range, first_carrier)
            && range_uses_carrier_domain(&overlap.second_range, second_carrier)
        {
            return Ok(Some((
                overlap.first_range.clone(),
                overlap.second_range.clone(),
            )));
        }
        match overlap
            .restrict_raw(
                &first_carrier.range(),
                &second_carrier.range(),
                &self.data.policy,
            )
            .map_err(|cause| self.invalid(pair.first_carrier_index, cause))?
        {
            Classification::Decided(overlap) => {
                Ok(overlap.map(|overlap| (overlap.first_range, overlap.second_range)))
            }
            Classification::Uncertain(reason) => Err(self.blocked_pair(pair, reason)),
        }
    }
}
