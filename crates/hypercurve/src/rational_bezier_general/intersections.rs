//! Intersect rational Bézier charts on the closed unit interval. Keep
//! paired visits distinct from the unpaired roots of two projections.
//! A common component needs correspondence evidence, and a supporting
//! line or circle alone supplies neither the trim nor the parameter map.

use super::*;
use crate::policy::{classification_after_work, decided_after_work, optional_predicate};

/// A shortcut can decline outright or report an inconclusive predicate.
/// Only those outcomes permit another solver. Preserve explicit resource
/// failures and poll even when the shortcut produced no evidence.
fn optional_contacts(
    attempt: Option<Classification<RationalBezierIntersectionContacts2>>,
) -> Classification<Option<RationalBezierIntersectionContacts2>> {
    match attempt {
        Some(result) => optional_predicate(result),
        None => decided_after_work(None),
    }
}

/// Keep the distinction between an inapplicable orientation (try the
/// reverse order) and a resource refusal (stop both orientations).
fn declined_orientation(
    reason: UncertaintyReason,
) -> Option<Classification<RationalBezierIntersectionContacts2>> {
    reason
        .is_resource_failure()
        .then_some(Classification::Uncertain(reason))
}

/// Check the fallback boundary independently of the cost of a particular
/// elimination. A storage refusal need not have exhausted a work counter.
#[test]
fn contact_fallback_distinguishes_resources_from_geometric_declines() {
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        assert_eq!(
            declined_orientation(reason),
            Some(Classification::Uncertain(reason))
        );
        assert_eq!(
            optional_contacts(Some(Classification::Uncertain(reason))),
            Classification::Uncertain(reason)
        );
    }
    assert_eq!(
        optional_contacts(Some(Classification::Uncertain(UncertaintyReason::Ordering))),
        Classification::Decided(None)
    );
    assert_eq!(declined_orientation(UncertaintyReason::Predicate), None);
    assert_eq!(optional_contacts(None), Classification::Decided(None));
}

impl RationalBezier2 {
    #[cfg(test)]
    /// Inspect the candidate projections before affine replay in kernel tests.
    ///
    /// After hull and shared-source checks, eliminate the homogeneous
    /// coordinate equations in each direction. Roots are retained as
    /// represented or algebraically isolated
    /// [`BezierParameter2`] values. The two projections are not paired or
    /// accepted as contacts until a later exact replay proves equal images.
    pub(crate) fn intersection_candidates(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveIntersectionCandidates2> {
        match self.intersection_candidates_classified(other, policy) {
            Ok(Classification::Decided(candidates)) => Ok(candidates),
            Ok(Classification::Uncertain(reason)) => Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                CurveFamily2::RationalBezier,
                reason,
            )),
            Err(cause) => Err(ExactCurveError::invalid(
                CurveOperation2::Intersection,
                CurveFamily2::RationalBezier,
                cause,
            )),
        }
    }

    /// Prepare a contact set with the first applicable native construction, or retain the
    /// two resultant projections for affine replay. Identity and reversal give full chart
    /// correspondences. Replay isolated crossings separately from these
    /// correspondences. Circle tables are indexed in supporting-point order.
    /// Degree elevation changes the control net without changing the parameter.
    pub(super) fn intersection_context_classified(
        &self,
        other: &Self,
        policy: &CurveContext,
        circle_relation: Option<&CircleCircleRelation>,
        first_circle_parameters: Option<&[CircularPointParameters]>,
        second_circle_parameters: Option<&[CircularPointParameters]>,
    ) -> CurveResult<Classification<RationalBezierIntersectionContextData>> {
        decided!(decided_after_work(()), Ok);
        let prepared = |contacts| {
            Ok(Classification::Decided(
                RationalBezierIntersectionContextData {
                    first: self.clone(),
                    second: other.clone(),
                    evidence: RationalBezierPairEvidence::Contacts(contacts),
                },
            ))
        };
        if self == other {
            let overlap = RationalBezierIntersectionOverlap2 {
                first_range: BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                ),
                second_range: BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                ),
                orientation: CurveOverlapOrientation2::Same,
                endpoint_inclusion: [true, true],
            };
            let contacts = decided!(self.replay_chart_overlap(other, overlap, policy)?, Ok);
            return prepared(contacts);
        }
        if self
            .homogeneous_controls()
            .iter()
            .rev()
            .eq(other.homogeneous_controls().iter())
            && self.weights().rev().eq(other.weights())
        {
            let overlap = RationalBezierIntersectionOverlap2 {
                first_range: BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                ),
                second_range: BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::one()),
                    BezierParameter2::Exact(Real::zero()),
                ),
                orientation: CurveOverlapOrientation2::Reversed,
                endpoint_inclusion: [true, true],
            };
            let contacts = decided!(self.replay_chart_overlap(other, overlap, policy)?, Ok);
            return prepared(contacts);
        }
        if decided!(self.certified_bounds_are_disjoint(other, policy), Ok) {
            return prepared(RationalBezierIntersectionContacts2::NoIntersection);
        }
        if let Some(contacts) = self.retained_lineage_intersection_contacts(other, policy)? {
            let contacts = decided!(contacts, Ok);
            return prepared(contacts);
        }
        if let Some(contacts) = self.circular_conic_intersection_contacts(
            other,
            policy,
            circle_relation,
            first_circle_parameters,
            second_circle_parameters,
        )? {
            let contacts = decided!(contacts, Ok);
            return prepared(contacts);
        }
        // Remember which line charts were proved affine in this pair. A
        // later circle solve needs that fact even if only one operand is a line.
        let (first_affine, second_affine) = {
            let first = self.exact_linear_parameterization_line();
            let second = other.exact_linear_parameterization_line();
            if let (Some(a), Some(b)) = (&first, &second)
                && let Some(contacts) = Self::retained_linear_image_contacts(a, b, policy)?
            {
                return prepared(decided!(contacts, Ok));
            }
            (first.is_some(), second.is_some())
        };
        if let Some(contacts) = decided!(
            optional_contacts(self.certified_linear_image_contacts(other, policy)?),
            Ok
        ) {
            return prepared(contacts);
        }

        // A line image can arrive degree-elevated through several native
        // carriers. Align it with the nonlinear operand before elimination so
        // the resultant does not retain parameterization-only base factors.
        if self.degree() < other.degree()
            && matches!(
                decided!(
                    optional_predicate(self.fit_exact_line_image_with_policy(policy)?),
                    Ok
                ),
                Some(BezierLineImageFitRelation::Fit(_))
            )
        {
            let elevated = match self.elevated_to_degree(other.degree()) {
                Ok(elevated) => elevated,
                Err(ExactCurveError::Blocked(blocker)) => {
                    return Ok(Classification::Uncertain(blocker.reason()));
                }
                Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
            };
            return elevated.intersection_context_classified(other, policy, None, None, None);
        }
        if other.degree() < self.degree()
            && matches!(
                decided!(
                    optional_predicate(other.fit_exact_line_image_with_policy(policy)?),
                    Ok
                ),
                Some(BezierLineImageFitRelation::Fit(_))
            )
        {
            let elevated = match other.elevated_to_degree(self.degree()) {
                Ok(elevated) => elevated,
                Err(ExactCurveError::Blocked(blocker)) => {
                    return Ok(Classification::Uncertain(blocker.reason()));
                }
                Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
            };
            return self.intersection_context_classified(&elevated, policy, None, None, None);
        }

        let line_image_contacts = if let Some(contacts) =
            self.exact_line_image_intersection_contacts(other, policy, Some(second_affine))?
        {
            Some(contacts)
        } else {
            other
                .exact_line_image_intersection_contacts(self, policy, Some(first_affine))?
                .map(|contacts| reverse_rational_intersection_contacts(decided!(contacts)))
        };
        if let Some(contacts) = decided!(optional_contacts(line_image_contacts), Ok) {
            return prepared(contacts);
        }
        if decided!(
            optional_predicate(self.shares_implicit_quadratic_conic(other, policy)),
            Ok
        ) == Some(true)
        {
            match self.replay_intersection_candidate_set(
                other,
                &CurveIntersectionCandidates2::<Vec<BezierParameter2>>::DegenerateResultant,
                policy,
            )? {
                Classification::Decided(
                    RationalBezierIntersectionContacts2::DegenerateResultant,
                ) => {}
                Classification::Decided(contacts) => {
                    return prepared(contacts);
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let special =
            if let Some(contacts) = self.implicit_conic_intersection_contacts(other, policy)? {
                Some(contacts)
            } else {
                other
                    .implicit_conic_intersection_contacts(self, policy)?
                    .map(|contacts| reverse_rational_intersection_contacts(decided!(contacts)))
            };
        if let Some(contacts) = decided!(optional_contacts(special), Ok) {
            return prepared(contacts);
        }
        // Bounds were already checked before the implicit-conic fast path.
        // Continue directly so an overlapping pair is not boxed and compared
        // a second time before resultant construction.
        match self.intersection_candidates_after_bounds_check(other, policy)? {
            Classification::Decided(candidates) => Ok(Classification::Decided(
                RationalBezierIntersectionContextData {
                    first: self.clone(),
                    second: other.clone(),
                    evidence: RationalBezierPairEvidence::Candidates {
                        projections: decided!(candidates.into_fixed_projections(), Ok),
                        contacts: Default::default(),
                    },
                },
            )),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Use segment parameters only when both charts have a certified affine
    /// parameterization. An interval overlap needs the correspondence solver.
    /// An undecided segment predicate remains an undecided contact report.
    fn retained_linear_image_contacts(
        first: &LineSeg2,
        second: &LineSeg2,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<RationalBezierIntersectionContacts2>>> {
        Ok(Some(
            match first.intersect_line_with_policy(second, policy)? {
                crate::LineLineIntersection::None => {
                    Classification::Decided(RationalBezierIntersectionContacts2::NoIntersection)
                }
                crate::LineLineIntersection::Point {
                    point,
                    a_param,
                    b_param,
                    kind,
                } => RationalBezierIntersectionContacts2::single(
                    RationalBezierIntersectionContact2 {
                        first_parameter: BezierParameter2::Exact(a_param),
                        second_parameter: BezierParameter2::Exact(b_param),
                        point: CurvePoint2::from(point),
                        certified_transverse: kind == crate::IntersectionKind::Crossing,
                        tangent_cross_sign: None,
                    },
                ),
                crate::LineLineIntersection::Overlap { .. } => return Ok(None),
                crate::LineLineIntersection::Uncertain { reason } => {
                    Classification::Uncertain(reason)
                }
            },
        ))
    }

    /// Intersect two straight images, then recover each isolated visit on
    /// its original chart. A missing unique inverse leaves general replay
    /// available. Collinear spans use the line-image overlap solver.
    pub(super) fn certified_linear_image_contacts(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<RationalBezierIntersectionContacts2>>> {
        let first = match self.fit_exact_line_image_with_policy(policy)? {
            Classification::Decided(BezierLineImageFitRelation::Fit(first)) => first,
            Classification::Decided(BezierLineImageFitRelation::NotLine) => return Ok(None),
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let second = match other.fit_exact_line_image_with_policy(policy)? {
            Classification::Decided(BezierLineImageFitRelation::Fit(second)) => second,
            Classification::Decided(BezierLineImageFitRelation::NotLine) => return Ok(None),
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        Ok(
            match first
                .line()
                .intersect_line_with_policy(second.line(), policy)?
            {
                crate::LineLineIntersection::None => Some(Classification::Decided(
                    RationalBezierIntersectionContacts2::NoIntersection,
                )),
                crate::LineLineIntersection::Point { point, kind, .. } => {
                    let unique_parameter = |curve: &Self| match unique_point_incidence_parameter(
                        curve, &point, policy,
                    ) {
                        Classification::Decided(Some(parameter)) => Ok(parameter),
                        Classification::Decided(None) => Err(UncertaintyReason::Predicate),
                        Classification::Uncertain(reason) => Err(reason),
                    };
                    let first_parameter = match unique_parameter(self) {
                        Ok(parameter) => parameter,
                        Err(reason) => {
                            return Ok(Some(Classification::Uncertain(reason)));
                        }
                    };
                    let second_parameter = match unique_parameter(other) {
                        Ok(parameter) => parameter,
                        Err(reason) => return Ok(Some(Classification::Uncertain(reason))),
                    };
                    Some(RationalBezierIntersectionContacts2::single(
                        RationalBezierIntersectionContact2 {
                            first_parameter,
                            second_parameter,
                            point: CurvePoint2::from(point),
                            certified_transverse: kind == crate::IntersectionKind::Crossing,
                            tangent_cross_sign: None,
                        },
                    ))
                }
                crate::LineLineIntersection::Overlap { .. } => {
                    match self.certified_line_image_overlap(other, policy) {
                        Classification::Decided(Some(overlap)) => Some(Classification::Decided(
                            RationalBezierIntersectionContacts2::Overlap(overlap),
                        )),
                        Classification::Decided(None) => None,
                        Classification::Uncertain(reason) => {
                            Some(Classification::Uncertain(reason))
                        }
                    }
                }
                crate::LineLineIntersection::Uncertain { reason } => {
                    Some(Classification::Uncertain(reason))
                }
            },
        )
    }

    #[cfg(test)]
    /// Inspect direct pair discovery and affine replay in kernel tests.
    ///
    /// The result distinguishes complete contact sets from partial algebraic
    /// replay. No raw resultant root is accepted as a contact without exact
    /// equality of both constructed affine coordinates.
    pub(crate) fn intersection_contacts(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<RationalBezierIntersectionContacts2> {
        match self.intersection_contacts_classified(other, policy) {
            Ok(Classification::Decided(contacts)) => Ok(contacts),
            Ok(Classification::Uncertain(reason)) => Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                CurveFamily2::RationalBezier,
                reason,
            )),
            Err(cause) => Err(ExactCurveError::invalid(
                CurveOperation2::Intersection,
                CurveFamily2::RationalBezier,
                cause,
            )),
        }
    }

    /// Discover paired visits for direct clients, including parallel-curve
    /// replay. Try a symbolic quadratic's implicit equation before line-side
    /// signs. Unresolved geometric shortcuts may yield to elimination. A
    /// resource refusal terminates the attempt, including on cached inputs.
    pub(crate) fn intersection_contacts_classified(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        decided!(decided_after_work(()), Ok);
        self.discover_intersection_contacts(other, policy)
            .map(classification_after_work)
    }

    /// Run direct contact discovery in predicate order. The caller checks the
    /// work scope around all exits, including identity and disjointness.
    fn discover_intersection_contacts(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        if decided!(self.certified_bounds_are_disjoint(other, policy), Ok) {
            return Ok(Classification::Decided(
                RationalBezierIntersectionContacts2::NoIntersection,
            ));
        }
        if let Some(contacts) = self.retained_lineage_intersection_contacts(other, policy)? {
            return Ok(contacts);
        }
        if let Some(contacts) = decided!(
            optional_contacts(self.certified_linear_image_contacts(other, policy)?),
            Ok
        ) {
            return Ok(Classification::Decided(contacts));
        }

        // A symbolic quadratic conic is better served by its implicit
        // equation than by direct Bernstein line-side signs. The latter can
        // exhaust the sign budget before the exact algebraic replay that is
        // specifically able to retain the symbolic coefficient field.
        if self.degree() == 2
            && self
                .weights()
                .any(|weight| weight.exact_rational_ref().is_none())
            && let Some(contacts) = decided!(
                optional_contacts(self.implicit_conic_intersection_contacts(other, policy)?),
                Ok
            )
        {
            return Ok(Classification::Decided(contacts));
        }
        if other.degree() == 2
            && other
                .weights()
                .any(|weight| weight.exact_rational_ref().is_none())
            && let Some(contacts) = decided!(
                optional_contacts(other.implicit_conic_intersection_contacts(self, policy)?),
                Ok
            )
        {
            return Ok(reverse_rational_intersection_contacts(contacts));
        }

        // A line-image shortcut can be unable to classify a transcendental
        // conic even though the implicit-conic route below can replay the
        // contact exactly. Only a geometric decline permits that fallback.
        if let Some(contacts) = decided!(
            optional_contacts(self.exact_line_image_intersection_contacts(other, policy, None)?),
            Ok
        ) {
            return Ok(Classification::Decided(contacts));
        }
        if let Some(contacts) = decided!(
            optional_contacts(other.exact_line_image_intersection_contacts(self, policy, None)?),
            Ok
        ) {
            return Ok(reverse_rational_intersection_contacts(contacts));
        }

        if let Some(contacts) = decided!(
            optional_contacts(self.implicit_conic_intersection_contacts(other, policy)?),
            Ok
        ) {
            return Ok(Classification::Decided(contacts));
        }
        if let Some(contacts) = decided!(
            optional_contacts(other.implicit_conic_intersection_contacts(self, policy)?),
            Ok
        ) {
            return Ok(reverse_rational_intersection_contacts(contacts));
        }
        if decided!(
            optional_predicate(self.shares_implicit_quadratic_conic(other, policy)),
            Ok
        ) == Some(true)
        {
            return self.replay_intersection_candidate_set(
                other,
                &CurveIntersectionCandidates2::<Vec<BezierParameter2>>::DegenerateResultant,
                policy,
            );
        }
        // Bounds were already checked before the implicit-conic fast path.
        // Continue directly so an overlapping or inconclusive pair is not
        // boxed and compared a second time before resultant construction.
        let candidates = decided!(
            self.intersection_candidates_after_bounds_check(other, policy)?,
            Ok
        );
        self.replay_intersection_candidate_set(other, &candidates, policy)
    }

    #[cfg(test)]
    /// Inspect unordered off-diagonal contacts or unresolved components in kernel tests.
    ///
    /// Both homogeneous coordinate-equality equations contain the universal
    /// `u - t` identity component. The self-contact authority divides that
    /// component exactly before elimination, projects the resulting symmetric
    /// system once, and reuses ordinary affine contact replay. A remaining
    /// positive-dimensional correspondence is reported as a degenerate
    /// resultant instead of being mistaken for isolated contacts.
    pub(crate) fn self_intersection_contacts(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<RationalBezierIntersectionContacts2> {
        match self.self_intersection_contacts_classified(policy) {
            Ok(Classification::Decided(contacts)) => Ok(contacts),
            Ok(Classification::Uncertain(reason)) => Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                CurveFamily2::RationalBezier,
                reason,
            )),
            Err(cause) => Err(ExactCurveError::invalid(
                CurveOperation2::Intersection,
                CurveFamily2::RationalBezier,
                cause,
            )),
        }
    }

    /// Exclude the identity diagonal using the curve's own point evidence.
    /// A remaining shared component need not reduce to isolated visits.
    pub(crate) fn self_intersection_contacts_classified(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        self.self_intersection_contacts_with_point_evidence_classified(policy, &mut |_| Ok(None))
    }

    /// An injective axis excludes distinct visits. Otherwise check the unit
    /// denominator and project the symmetric residual after diagonal removal.
    /// Both axes borrow the same roots. Allow the caller to supply missing
    /// point evidence during replay. Keep one copy of each unordered
    /// pair with its tangent information.
    pub(crate) fn self_intersection_contacts_with_point_evidence_classified(
        &self,
        policy: &CurveContext,
        fallback_point_evidence: &mut dyn FnMut(
            &BezierParameter2,
        ) -> CurveResult<Option<CurvePoint2>>,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        decided!(decided_after_work(()), Ok);
        if decided!(self.has_certified_injective_axis(policy), Ok) {
            return Ok(decided_after_work(
                RationalBezierIntersectionContacts2::NoIntersection,
            ));
        }
        if let Classification::Uncertain(reason) =
            self.denominator_sign(&crate::CurveParameterRange2::unit())
        {
            return Ok(Classification::Uncertain(reason));
        }
        let basis = self.homogeneous_power_basis()?;
        let equations = decided!(rational_self_intersection_residual_system(basis), Ok);
        let candidates = decided!(
            project_symmetric_self_intersection_system(&equations, policy)?,
            Ok
        );
        let replayed = match &candidates {
            ResultantParameterProjection::Empty => {
                RationalBezierIntersectionContacts2::NoIntersection
            }
            ResultantParameterProjection::Degenerate => {
                RationalBezierIntersectionContacts2::DegenerateResultant
            }
            ResultantParameterProjection::Parameters(parameters)
            | ResultantParameterProjection::SelectedParameters(parameters) => decided!(
                self.replay_intersection_candidates_with_pair_filter(
                    self,
                    parameters,
                    parameters,
                    true,
                    Some(&equations),
                    Some(fallback_point_evidence),
                    policy,
                )?,
                Ok
            ),
        };
        retain_unordered_rational_self_contacts(replayed, basis, policy)
            .map(classification_after_work)
    }

    /// For distinct restrictions sharing a root without a joint injectivity
    /// proof, separate the shared source interval from residual contacts.
    /// Restore a common endpoint when the intervals only touch. A residual
    /// component or incomplete replay cannot certify a lone overlap.
    pub(super) fn retained_lineage_intersection_contacts(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<RationalBezierIntersectionContacts2>>> {
        if !Shared::ptr_eq(&self.data.lineage.root, &other.data.lineage.root)
            || self == other
            || (self
                .homogeneous_controls()
                .iter()
                .rev()
                .eq(other.homogeneous_controls().iter())
                && self.weights().rev().eq(other.weights()))
        {
            return Ok(None);
        }
        for curve in [self, other] {
            if let Classification::Uncertain(reason) = curve.retain_root_image_injectivity(policy) {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        }
        if self.has_injective_root_chart(policy) && other.has_injective_root_chart(policy) {
            return Ok(None);
        }

        let source_overlap = match self.retained_source_parameter_overlap(other, policy) {
            Classification::Decided(overlap) => overlap,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let first = self.source_parameter_range();
        let second = other.source_parameter_range();
        let numerator = [first.start() - second.start(), first.end() - first.start()];
        let denominator = [second.end() - second.start(), Real::zero()];
        self.replay_correspondence_residual(other, source_overlap, numerator, denominator, policy)
            .map(Some)
    }

    /// An overlap can coexist with isolated crossings. A nonlinear conic
    /// has no node, and a common strictly monotone axis rules out distinct
    /// visits. Otherwise recover the projective map from the control nets,
    /// including for independently constructed restrictions. Endpoint pairs
    /// alone do not establish a parameter correspondence.
    fn replay_chart_overlap(
        &self,
        other: &Self,
        overlap: RationalBezierIntersectionOverlap2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        use RationalBezierOverlapParameterCorrespondence2 as Map;
        if self.degree() < 3
            || other.degree() < 3
            || decided!(self.has_certified_injective_union(other, false, policy), Ok)
        {
            return Ok(Classification::Decided(
                RationalBezierIntersectionContacts2::Overlap(overlap),
            ));
        }
        let map = decided!(Map::for_overlap(self, other, &overlap, policy), Ok);
        let coefficients = match map {
            Map::Identity | Map::UnitComplement => {
                Some(endpoint_projective_parameter_coefficients(
                    &Real::one(),
                    matches!(map, Map::UnitComplement),
                    true,
                ))
            }
            Map::EndpointProjective {
                second_to_first_scale,
                reversed,
            } => Some(endpoint_projective_parameter_coefficients(
                &second_to_first_scale,
                reversed,
                true,
            )),
            Map::RangeProjective {
                second_to_first_scale,
                reversed,
            } => range_projective_parameter_coefficients(
                overlap.first_range(),
                overlap.second_range(),
                &second_to_first_scale,
                reversed,
                true,
            ),
            Map::General { .. } => None,
        };
        let Some((numerator, denominator)) = coefficients else {
            if decided!(
                optional_predicate(self.shares_implicit_quadratic_conic(other, policy)),
                Ok
            ) == Some(true)
            {
                return Ok(Classification::Decided(
                    RationalBezierIntersectionContacts2::Overlap(overlap),
                ));
            }
            return Ok(Classification::Decided(
                RationalBezierIntersectionContacts2::DegenerateResultant,
            ));
        };
        self.replay_correspondence_residual(other, Some(overlap), numerator, denominator, policy)
    }

    /// Project the remaining equations, verify finite pairs on both original
    /// charts and remove visits lying on the known correspondence. A missing
    /// overlap here denotes two restrictions of a common source that may
    /// still touch at an endpoint. An unresolved residual cannot certify
    /// an overlap alone.
    fn replay_correspondence_residual(
        &self,
        other: &Self,
        source_overlap: Option<RationalBezierIntersectionOverlap2>,
        numerator: [Real; 2],
        denominator: [Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        let correspondence = decided!(correspondence_grid(&numerator, &denominator), Ok);
        let equations = decided!(
            rational_correspondence_residual_system(self, other, &correspondence)?,
            Ok
        );
        let candidates = decided!(project_rational_residual_system(&equations, policy)?, Ok);
        let replayed = if matches!(
            candidates,
            CurveIntersectionCandidates2::DegenerateResultant
        ) {
            RationalBezierIntersectionContacts2::DegenerateResultant
        } else {
            decided!(
                self.replay_intersection_candidate_set(other, &candidates, policy)?,
                Ok
            )
        };
        let affine = (denominator[1] == Real::zero()).then_some((&numerator, &denominator[0]));
        let replayed = decided!(
            Self::remove_corresponding_contacts(replayed, &correspondence, affine, policy)?,
            Ok
        );
        let replayed = if !replayed.needs_tangent_signs() {
            replayed
        } else {
            let tangent_cross = decided!(
                rational_pair_tangent_cross_polynomial(
                    self.homogeneous_power_basis()?,
                    other.homogeneous_power_basis()?,
                ),
                Ok
            );
            decided!(
                retain_rational_contact_tangent_cross_signs(replayed, &tangent_cross, policy)?,
                Ok
            )
        };

        let replayed = if source_overlap.is_none() {
            let identity_contacts =
                decided!(self.retained_lineage_touch_contacts(other, policy)?, Ok);
            decided!(
                append_complete_rational_contacts(replayed, identity_contacts),
                Ok
            )
        } else {
            replayed
        };
        let result = match (source_overlap, replayed) {
            (None, replayed) => replayed,
            (Some(overlap), RationalBezierIntersectionContacts2::NoIntersection) => {
                RationalBezierIntersectionContacts2::Overlap(overlap)
            }
            (Some(overlap), RationalBezierIntersectionContacts2::Contacts(contacts)) => {
                RationalBezierIntersectionContacts2::ContactsAndOverlap { contacts, overlap }
            }
            (
                Some(_),
                RationalBezierIntersectionContacts2::Incomplete { .. }
                | RationalBezierIntersectionContacts2::DegenerateResultant,
            ) => RationalBezierIntersectionContacts2::DegenerateResultant,
            (Some(_), RationalBezierIntersectionContacts2::Overlap(_))
            | (Some(_), RationalBezierIntersectionContacts2::ContactsAndOverlap { .. }) => {
                unreachable!("residual replay cannot produce an image overlap")
            }
        };
        Ok(Classification::Decided(result))
    }

    /// Remove visits satisfying the certified first-to-second parameter map.
    /// Use the scalar image for an affine chart. For a fractional map check
    /// `D(t)u − N(t)` directly. A pole outside the common interval excludes
    /// the correspondence there, while both original curves may be finite.
    fn remove_corresponding_contacts(
        replayed: RationalBezierIntersectionContacts2,
        correspondence: &BivariatePolynomial,
        affine: Option<(&[Real; 2], &Real)>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        if let Some((_, scale)) = affine
            && is_zero(scale, policy) != Some(false)
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        let retain = |contacts: Shared<[RationalBezierIntersectionContact2]>| -> CurveResult<
            Classification<Shared<[RationalBezierIntersectionContact2]>>,
        > {
            let mut retained = decided!(crate::storage::workspace(contacts.len()), Ok);
            for contact in contacts.iter() {
                let first = contact.first_parameter();
                let second = contact.second_parameter();
                let on_map = if let Some((numerator, scale)) = affine {
                    rational_parameter_image_matches(
                        first,
                        second,
                        numerator,
                        std::slice::from_ref(scale),
                        policy,
                    )?
                } else {
                    crate::bezier_offset::signed_bivariate_at_parameter_pair(
                        correspondence,
                        first,
                        second,
                        policy,
                    )?
                    .map(|sign| sign == RealSign::Zero)
                };
                if !decided!(on_map, Ok) {
                    retained.push(contact.clone());
                }
            }
            Ok(crate::storage::share_slice(retained))
        };
        Ok(match replayed {
            RationalBezierIntersectionContacts2::Contacts(contacts) => match retain(contacts)? {
                Classification::Decided(contacts) if contacts.is_empty() => {
                    Classification::Decided(RationalBezierIntersectionContacts2::NoIntersection)
                }
                Classification::Decided(contacts) => {
                    Classification::Decided(RationalBezierIntersectionContacts2::Contacts(contacts))
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
            RationalBezierIntersectionContacts2::Incomplete {
                contacts,
                candidates,
            } => match retain(contacts)? {
                Classification::Decided(contacts) => {
                    Classification::Decided(RationalBezierIntersectionContacts2::Incomplete {
                        contacts,
                        candidates,
                    })
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
            replayed => Classification::Decided(replayed),
        })
    }

    /// Compare the four endpoint pairs in root coordinates after excluding
    /// positive-length source overlap. Equal visits have the same source point
    /// and supply no transverse crossing certificate.
    pub(super) fn retained_lineage_touch_contacts(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<RationalBezierIntersectionContact2>>> {
        let mut contacts = Vec::new();
        for (first_parameter, first_source) in [
            (Real::zero(), self.source_parameter_range().start()),
            (Real::one(), self.source_parameter_range().end()),
        ] {
            for (second_parameter, second_source) in [
                (Real::zero(), other.source_parameter_range().start()),
                (Real::one(), other.source_parameter_range().end()),
            ] {
                match compare_reals(first_source, second_source, policy) {
                    Some(Ordering::Equal) => {
                        let point =
                            decided!(self.point_at_classified(&first_parameter, policy), Ok);
                        decided!(
                            crate::storage::push(
                                &mut contacts,
                                RationalBezierIntersectionContact2 {
                                    first_parameter: BezierParameter2::Exact(
                                        first_parameter.clone()
                                    ),
                                    second_parameter: BezierParameter2::Exact(
                                        second_parameter.clone()
                                    ),
                                    point: CurvePoint2::from(point),
                                    certified_transverse: false,
                                    tangent_cross_sign: None,
                                }
                            ),
                            Ok
                        );
                    }
                    Some(_) => {}
                    None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
                }
            }
        }
        Ok(Classification::Decided(contacts))
    }

    /// Substitute the other chart into a nonsingular quadratic support,
    /// discard poles, and map each selected root back into the conic domain.
    /// Without a quadratic inverse frame, leave the opposite orientation
    /// and general elimination available to recover all visits.
    /// A simple substitution root certifies transversality. A vanishing
    /// polynomial needs a different shared-component proof.
    pub(super) fn implicit_conic_intersection_contacts(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<RationalBezierIntersectionContacts2>>> {
        if quadratic_conic_parameter_frame(self).is_none() {
            return Ok(None);
        }
        let conic = match self.implicit_quadratic_conic(policy) {
            Classification::Decided(Some(conic)) => conic,
            Classification::Decided(None) => return Ok(None),
            Classification::Uncertain(reason) => return Ok(declined_orientation(reason)),
        };
        // Exact degree elevation preserves the authored local parameter, but
        // carrying its redundant higher-degree basis into rational root-image
        // transport can force dozens of unnecessary isolator refinements.
        // Recover an exact linear homogeneous representative only for the
        // allocation-light all-rational case. Every inverse-elevation step is
        // replayed below; mixed and symbolic Real carriers retain the general
        // certified path unchanged.
        let reduced_other = other.exact_linear_homogeneous_representative(policy)?;
        let parameter_curve = reduced_other.as_ref().unwrap_or(other);
        let other_basis = parameter_curve.homogeneous_power_basis()?;
        let substituted = match substitute_implicit_conic(conic, other_basis) {
            Classification::Decided(coefficients) => coefficients,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let polynomial =
            match BezierParameterPolynomial::try_new_power_basis_with_policy(substituted, policy) {
                Ok(Classification::Decided(polynomial)) => polynomial,
                Ok(Classification::Uncertain(reason)) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
                Err(CurveError::InvalidBezierPolynomial) => return Ok(None),
                Err(error) => return Err(error),
            };
        let other_parameters = match polynomial.isolate_unit_interval_roots_with_policy(policy)? {
            Classification::Decided(parameters) => parameters,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        if other_parameters.is_empty() {
            return Ok(Some(Classification::Decided(
                RationalBezierIntersectionContacts2::NoIntersection,
            )));
        }
        let simple_roots = polynomial.simple_root_classifications(&other_parameters, policy)?;
        // A discarded projective root must not hide a refused multiplicity check.
        for result in &simple_roots {
            if let Classification::Uncertain(reason) = result
                && reason.is_resource_failure()
            {
                return Ok(Some(Classification::Uncertain(*reason)));
            }
        }
        let parameter_map = match conic_parameter_map(self, parameter_curve, policy)? {
            Classification::Decided(parameter_map) => parameter_map,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let primary_parameter_candidate = match conic_parameter_candidate(
            polynomial.coefficients(),
            (&parameter_map.primary.0, &parameter_map.primary.1),
            policy,
        )? {
            Classification::Decided(candidate) => candidate,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let mut contacts = match crate::storage::workspace(other_parameters.len()) {
            Classification::Decided(buffer) => buffer,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let common_weight_sign = matches!(
            other.control_weight_sign(),
            Classification::Decided(RealSign::Positive | RealSign::Negative)
        );
        let strict = policy.strict_counterpart();
        for (parameter, simple_root) in other_parameters.iter().zip(simple_roots) {
            // Clearing the implicit equation also retains projective contacts
            // at infinity. Only finite points may enter affine contact replay.
            // Common-sign Bernstein weights certify every root on this unit
            // chart; mixed weights require the original source denominator.
            if !common_weight_sign {
                match signed_coefficients_at_parameter(
                    &other.homogeneous_power_basis()?.weight,
                    parameter,
                    &strict,
                )? {
                    Classification::Decided(RealSign::Zero) => continue,
                    Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Some(Classification::Uncertain(reason)));
                    }
                }
            }
            // The quadratic frame is nonsingular and the source denominator
            // is nonzero at this selected contact. Consequently a
            // simple root of the cleared implicit substitution has nonzero
            // directional derivative, which is exactly transversality of the
            // two regular affine images. Multiple or undecided roots retain
            // the existing tangent-based fallback.
            let certified_transverse = matches!(simple_root, Classification::Decided(true));
            let mapped = conic_parameter_from_curve_parameter(
                &parameter_map,
                &primary_parameter_candidate,
                polynomial.coefficients(),
                parameter,
                reduced_other.is_some(),
                policy,
            )?;
            match mapped {
                Classification::Decided(Some(conic_parameter)) => {
                    let point = match parameter {
                        BezierParameter2::Exact(_) => {
                            match exact_contact_point_evidence(other, parameter, policy)? {
                                Classification::Decided(point) => point,
                                Classification::Uncertain(reason)
                                    if reason.is_resource_failure()
                                        || reason == UncertaintyReason::Boundary =>
                                {
                                    return Ok(Some(Classification::Uncertain(reason)));
                                }
                                Classification::Uncertain(_) => match exact_contact_point_evidence(
                                    self,
                                    &conic_parameter,
                                    policy,
                                )? {
                                    Classification::Decided(point) => point,
                                    Classification::Uncertain(reason) => {
                                        return Ok(Some(Classification::Uncertain(reason)));
                                    }
                                },
                            }
                        }
                        BezierParameter2::Algebraic(parameter) => CurvePoint2::from(
                            RationalBezierAlgebraicPointImage2::from_parametric_source(
                                other.clone(),
                                parameter.clone(),
                                policy,
                            )?,
                        ),
                    };
                    contacts.push(RationalBezierIntersectionContact2 {
                        first_parameter: conic_parameter,
                        second_parameter: parameter.clone(),
                        point,
                        certified_transverse,
                        tangent_cross_sign: None,
                    });
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            }
        }
        Ok(Some(RationalBezierIntersectionContacts2::complete(
            contacts,
        )))
    }

    /// Undo verified degree elevations of an all-rational homogeneous net.
    /// Only a degree-one result is useful here. Its original parameter is
    /// preserved even if unequal weights make its affine speed nonconstant.
    pub(super) fn exact_linear_homogeneous_representative(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<Self>> {
        if self.degree() <= 1
            || self
                .weights()
                .any(|value| value.exact_rational_ref().is_none())
            || self.homogeneous_controls().iter().any(|point| {
                point.x().exact_rational_ref().is_none() || point.y().exact_rational_ref().is_none()
            })
        {
            return Ok(None);
        }
        let reduced = crate::policy::require_projection(crate::policy::optional_specialization(
            self.retained_minimal_degree_representative(policy)?,
        ))?;
        Ok(reduced.filter(|curve| curve.degree() == 1))
    }

    /// Intersect this chart with a segment traced by the other. The circle
    /// shortcut requires affine segment parameters. Otherwise transfer
    /// supporting-line roots through an affine coordinate graph when available,
    /// clipping to the finite segment. Decline when the chart needs a more
    /// general inverse, leaving conic substitution or elimination available.
    ///
    /// `other_affine` records whether this pair already proved the other
    /// chart affine. Direct callers pass `None` to check only if needed.
    /// A refused point inverse blocks the circle shortcut and its fallback.
    fn exact_line_image_intersection_contacts(
        &self,
        other: &Self,
        policy: &CurveContext,
        other_affine: Option<bool>,
    ) -> CurveResult<Option<Classification<RationalBezierIntersectionContacts2>>> {
        let line = match other.fit_exact_line_image_with_policy(policy)? {
            Classification::Decided(BezierLineImageFitRelation::Fit(fit)) => fit,
            Classification::Decided(BezierLineImageFitRelation::NotLine) => return Ok(None),
            Classification::Uncertain(reason) => return Ok(declined_orientation(reason)),
        };
        match self.fit_exact_line_image_with_policy(policy)? {
            Classification::Decided(BezierLineImageFitRelation::Fit(_)) => return Ok(None),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
            _ => {}
        }
        // The circle solve below publishes segment fractions directly.
        // A fit proves the image only. Nonlinear charts can visit a point
        // more than once and need replay in their own parameter.
        if self.degree() == 2
            && let Some(circle) = self.data.lineage.root.circular_conic.get()
            && other_affine.unwrap_or_else(|| other.exact_linear_parameterization_line().is_some())
        {
            let (line_dx, line_dy) = line.line().delta();
            let (from_center_x, from_center_y) = line.line().start().delta_from(&circle.center);
            let one = Real::one();
            let start_residual = Real::signed_product_sum(
                [true, true, false],
                [
                    [&from_center_x, &from_center_x],
                    [&from_center_y, &from_center_y],
                    [&circle.radius_squared, &one],
                ],
            );
            let (end_from_center_x, end_from_center_y) =
                line.line().end().delta_from(&circle.center);
            let end_residual = Real::signed_product_sum(
                [true, true, false],
                [
                    [&end_from_center_x, &end_from_center_x],
                    [&end_from_center_y, &end_from_center_y],
                    [&circle.radius_squared, &one],
                ],
            );
            let matches_curve_endpoint = |point: &Point2| {
                [self.start(), self.end()].into_iter().any(|endpoint| {
                    point == endpoint
                        || is_zero(&point.distance_squared(endpoint), policy) == Some(true)
                })
            };
            let point_on_curve = |point: &Point2| {
                if matches_curve_endpoint(point) {
                    return Classification::Decided(true);
                }
                let result = decided!(crate::policy::optional_coordinate_proof(
                    self.point_incidence_on_range(
                        point,
                        &crate::CurveParameterRange2::unit(),
                        policy
                    ),
                ));
                Classification::Decided(matches!(
                    result,
                    Some(RationalBezierPointIncidence2::Parameters(parameters)) if !parameters.is_empty()
                ))
            };
            let start_on_curve = match point_on_curve(line.line().start()) {
                Classification::Decided(found) => found,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            };
            let end_on_curve = match point_on_curve(line.line().end()) {
                Classification::Decided(found) => found,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            };
            let start_value = if start_on_curve || is_zero(&start_residual, policy) == Some(true) {
                Real::zero()
            } else {
                start_residual.clone()
            };
            let end_value = if end_on_curve || is_zero(&end_residual, policy) == Some(true) {
                Real::zero()
            } else {
                end_residual
            };
            for (point, line_parameter, radius_x, radius_y, residual, at_start) in [
                (
                    line.line().start(),
                    Real::zero(),
                    &from_center_x,
                    &from_center_y,
                    &start_value,
                    true,
                ),
                (
                    line.line().end(),
                    Real::one(),
                    &end_from_center_x,
                    &end_from_center_y,
                    &end_value,
                    false,
                ),
            ] {
                let radial_direction = Real::dot2_refs([radius_x, radius_y], [&line_dx, &line_dy]);
                let inward_parameter_direction = if at_start {
                    radial_direction.clone()
                } else {
                    -radial_direction.clone()
                };
                let certified_orthogonal = is_zero(&radial_direction, policy) == Some(true)
                    || (is_zero(&(radius_x - radius_y), policy) == Some(true)
                        && is_zero(&(&line_dx + &line_dy), policy) == Some(true))
                    || (is_zero(&(radius_x + radius_y), policy) == Some(true)
                        && is_zero(&(&line_dx - &line_dy), policy) == Some(true))
                    || (is_zero(radius_x, policy) == Some(true)
                        && is_zero(&line_dy, policy) == Some(true))
                    || (is_zero(radius_y, policy) == Some(true)
                        && is_zero(&line_dx, policy) == Some(true));
                let direction_moves_outside = matches!(
                    real_sign(&inward_parameter_direction, policy),
                    Some(RealSign::Positive)
                );
                let mut curve_parameters = Vec::new();
                for (endpoint, parameter) in
                    [(self.start(), Real::zero()), (self.end(), one.clone())]
                {
                    if (point == endpoint
                        || is_zero(&point.distance_squared(endpoint), policy) == Some(true))
                        && let Classification::Uncertain(reason) = crate::storage::push(
                            &mut curve_parameters,
                            BezierParameter2::Exact(parameter),
                        )
                    {
                        return Ok(declined_orientation(reason));
                    }
                }
                if curve_parameters.is_empty() {
                    match self.point_incidence_on_range(
                        point,
                        &crate::CurveParameterRange2::unit(),
                        policy,
                    )? {
                        Classification::Decided(RationalBezierPointIncidence2::Parameters(
                            parameters,
                        )) => curve_parameters = parameters,
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(declined_orientation(reason));
                        }
                        _ => {}
                    }
                }
                if curve_parameters.is_empty()
                    && let Classification::Decided(Some(parameter)) =
                        quadratic_conic_point_parameter(point, self, policy)
                {
                    match self.point_at_classified(&parameter, policy) {
                        Classification::Decided(image)
                            if is_zero(&image.distance_squared(point), policy) == Some(true) =>
                        {
                            if let Classification::Uncertain(reason) = crate::storage::push(
                                &mut curve_parameters,
                                BezierParameter2::Exact(parameter),
                            ) {
                                return Ok(declined_orientation(reason));
                            }
                        }
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(declined_orientation(reason));
                        }
                        _ => {}
                    }
                }
                let point_is_on_full_circle = is_zero(residual, policy) == Some(true);
                if (point_is_on_full_circle || !curve_parameters.is_empty())
                    && (certified_orthogonal || direction_moves_outside)
                {
                    if let [curve_parameter] = curve_parameters.as_slice() {
                        return Ok(Some(RationalBezierIntersectionContacts2::single(
                            RationalBezierIntersectionContact2 {
                                first_parameter: curve_parameter.clone(),
                                second_parameter: BezierParameter2::Exact(line_parameter),
                                point: CurvePoint2::from(point.clone()),
                                certified_transverse: direction_moves_outside,
                                tangent_cross_sign: None,
                            },
                        )));
                    }
                    if point_is_on_full_circle && certified_orthogonal {
                        let outside = || {
                            let Some(bounds) =
                                decided!(optional_predicate(self.certified_bounds_classified()))
                            else {
                                return Classification::Decided(false);
                            };
                            optional_predicate(bounds.contains_point_with_policy(point, policy))
                                .map(|inside| inside == Some(false))
                        };
                        match outside() {
                            Classification::Uncertain(reason) => {
                                return Ok(Some(Classification::Uncertain(reason)));
                            }
                            Classification::Decided(false) => {}
                            Classification::Decided(true) => {
                                return Ok(Some(Classification::Decided(
                                    RationalBezierIntersectionContacts2::NoIntersection,
                                )));
                            }
                        }
                    }
                }
            }
            let half_linear =
                Real::dot2_refs([&from_center_x, &from_center_y], [&line_dx, &line_dy]);
            let quadratic = Real::dot2_refs([&line_dx, &line_dy], [&line_dx, &line_dy]);
            let roots = polynomial_roots_in_unit_interval_with_endpoints(
                start_value.clone(),
                Real::from(2_i8) * half_linear,
                quadratic,
                &start_value,
                &end_value,
                policy,
            );
            if let Classification::Uncertain(reason) = roots
                && reason.is_resource_failure()
            {
                return Ok(Some(Classification::Uncertain(reason)));
            }
            if let Classification::Decided(roots) = roots {
                let mut replayed = Vec::new();
                for line_parameter in roots {
                    let point = Point2::new(
                        line.line().start().x() + &line_dx * &line_parameter,
                        line.line().start().y() + &line_dy * &line_parameter,
                    );
                    let mut curve_parameters =
                        [(self.start(), Real::zero()), (self.end(), one.clone())].map(
                            |(endpoint, parameter)| {
                                (point == *endpoint
                                    || is_zero(&point.distance_squared(endpoint), policy)
                                        == Some(true))
                                .then_some(BezierParameter2::Exact(parameter))
                            },
                        );
                    if curve_parameters.iter().all(Option::is_none) {
                        match quadratic_conic_point_parameter(&point, self, policy) {
                            Classification::Decided(Some(parameter)) => {
                                curve_parameters[0] = Some(BezierParameter2::Exact(parameter))
                            }
                            Classification::Decided(None) => continue,
                            Classification::Uncertain(reason) => {
                                return Ok(Some(Classification::Uncertain(reason)));
                            }
                        }
                    }
                    let (radius_x, radius_y) = point.delta_from(&circle.center);
                    let certified_transverse = match is_zero(
                        &Real::dot2_refs([&radius_x, &radius_y], [&line_dx, &line_dy]),
                        policy,
                    ) {
                        Some(value) => !value,
                        None => {
                            return Ok(Some(Classification::Uncertain(
                                UncertaintyReason::RealSign,
                            )));
                        }
                    };
                    for curve_parameter in curve_parameters.into_iter().flatten() {
                        if let Classification::Uncertain(reason) = crate::storage::push(
                            &mut replayed,
                            RationalBezierIntersectionContact2 {
                                first_parameter: curve_parameter,
                                second_parameter: BezierParameter2::Exact(line_parameter.clone()),
                                point: CurvePoint2::from(point.clone()),
                                certified_transverse,
                                tangent_cross_sign: None,
                            },
                        ) {
                            return Ok(declined_orientation(reason));
                        }
                    }
                }
                return Ok(Some(RationalBezierIntersectionContacts2::complete(
                    replayed,
                )));
            }
        }
        let supporting_contacts = match self.relation_to_line_with_contacts(line.line(), policy) {
            Classification::Decided(relation) => relation,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let contacts = match supporting_contacts {
            BezierLineContactRelation::ControlHullDisjoint { .. }
            | BezierLineContactRelation::NoContact => Vec::new(),
            BezierLineContactRelation::OnSupportingLine => return Ok(None),
            BezierLineContactRelation::Contacts { contacts } => contacts,
        };
        let mut parameter_graph = None;
        for axis in [Axis2::X, Axis2::Y] {
            match other.polynomial_graph(axis, policy) {
                Ok(Classification::Decided(Some(graph))) => {
                    parameter_graph = Some(graph);
                    break;
                }
                Ok(Classification::Uncertain(reason)) if reason.is_resource_failure() => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
                Err(CurveError::Blocked { reason }) if reason.is_resource_failure() => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
                _ => {}
            }
        }
        let Some(parameter_graph) = parameter_graph else {
            return Ok(None);
        };
        let basis = self.homogeneous_power_basis()?;
        let (parameter_numerator, parameter_denominator) =
            match parameter_graph.parameter_map(basis) {
                Classification::Decided(rows) => rows,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            };
        let mut replayed = match crate::storage::workspace(contacts.len()) {
            Classification::Decided(buffer) => buffer,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        // The affine coordinate graph proves the segment chart regular.
        // A side change alone does not prove that the other tangent crosses it.
        let mut tangent_sign = self.line_contact_tangent_signs(line.line(), policy);
        for contact in contacts {
            let source_parameter = contact.parameter().clone();
            let parameter = match source_parameter
                .clone()
                .promote_represented_exact_point_with_policy(policy)?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
                Classification::Uncertain(_) => source_parameter,
            };
            let (other_parameter, point) = if let Some(parameter_value) = parameter.scalar() {
                let point = match self.point_at_classified(parameter_value, policy) {
                    Classification::Decided(point) => point,
                    Classification::Uncertain(reason) => {
                        return Ok(Some(Classification::Uncertain(reason)));
                    }
                };
                let other_parameter = if other.exact_linear_parameterization_line().is_some() {
                    let coordinate = match parameter_graph.axis {
                        Axis2::X => point.x(),
                        Axis2::Y => point.y(),
                    };
                    let mapped = ((coordinate - &parameter_graph.origin) / &parameter_graph.scale)?;
                    match in_closed_unit_interval(&mapped, policy) {
                        Some(true) => BezierParameter2::Exact(mapped),
                        Some(false) => continue,
                        None => {
                            return Ok(Some(Classification::Uncertain(
                                UncertaintyReason::Ordering,
                            )));
                        }
                    }
                } else {
                    match unique_point_incidence_parameter(other, &point, policy) {
                        Classification::Decided(Some(parameter)) => parameter,
                        Classification::Decided(None) => {
                            return Ok(Some(Classification::Uncertain(
                                UncertaintyReason::Predicate,
                            )));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Some(Classification::Uncertain(reason)));
                        }
                    }
                };
                (other_parameter, CurvePoint2::from(point))
            } else {
                let root = parameter_root_representation(&parameter, policy)?;
                let candidate = match conic_parameter_candidate(
                    &root.polynomial_coefficients,
                    (&parameter_numerator, &parameter_denominator),
                    policy,
                )? {
                    Classification::Decided(candidate) => candidate,
                    Classification::Uncertain(reason) => return Ok(declined_orientation(reason)),
                };
                let mapped = match rational_image_parameter(&root, &candidate, policy)? {
                    Classification::Decided(mapped) => Classification::Decided(mapped),
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Some(Classification::Uncertain(reason)));
                    }
                    Classification::Uncertain(_) => {
                        real_coefficient_rational_image_parameter(&parameter, &candidate, policy)?
                    }
                };
                let mapped = match mapped {
                    Classification::Decided(mapped) => mapped,
                    Classification::Uncertain(reason) => return Ok(declined_orientation(reason)),
                };
                let Some(mapped) = mapped else {
                    continue;
                };
                let point = match exact_contact_point_evidence(other, &mapped, policy)? {
                    Classification::Decided(point) => point,
                    Classification::Uncertain(UncertaintyReason::Boundary) => return Ok(None),
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Some(Classification::Uncertain(reason)));
                    }
                    Classification::Uncertain(_) => {
                        match exact_contact_point_evidence(self, &parameter, policy)? {
                            Classification::Decided(point) => point,
                            Classification::Uncertain(reason) => {
                                return Ok(declined_orientation(reason));
                            }
                        }
                    }
                };
                (mapped, point)
            };
            let sign = match optional_predicate(tangent_sign(&contact)?) {
                Classification::Decided(sign) => sign,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            };
            replayed.push(RationalBezierIntersectionContact2 {
                first_parameter: parameter,
                second_parameter: other_parameter,
                point,
                certified_transverse: matches!(sign, Some(RealSign::Negative | RealSign::Positive)),
                // Zero is independent of line traversal and operand order.
                tangent_cross_sign: sign.filter(|s| *s == RealSign::Zero),
            });
        }
        Ok(Some(RationalBezierIntersectionContacts2::complete(
            replayed,
        )))
    }

    /// Use a cached inverse without copying its slice. Missing entries need
    /// local incidence, while a cached refusal must reach the pair query.
    fn circle_visits<'a>(
        &self,
        point: &Point2,
        cached: Option<&'a CircularPointParameters>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::borrow::Cow<'a, [BezierParameter2]>>> {
        use std::borrow::Cow;
        match cached {
            Some(Classification::Decided(visits)) => {
                Ok(Classification::Decided(Cow::Borrowed(visits)))
            }
            Some(Classification::Uncertain(reason)) => Ok(Classification::Uncertain(*reason)),
            None => Ok(self
                .retained_circle_point_parameters(point, policy)?
                .map(Cow::Owned)),
        }
    }

    /// Recognize both circles under strict predicates before caching support.
    /// For each tangent or secant point, pair every admitted visit on each
    /// chart. A strict miss on either side excludes the point even if
    /// the other inverse is unresolved. Retry only unresolved charts
    /// when a terminal is allowed. Borrow decided rows from the strict
    /// table or keep the local inverse alive for the product. Reserve every pair for a point before publishing contacts.
    /// A refused final slice also withholds all pairs. Coincident supports
    /// need an independent correspondence proof.
    pub(super) fn circular_conic_intersection_contacts(
        &self,
        other: &Self,
        policy: &CurveContext,
        circle_relation: Option<&CircleCircleRelation>,
        first_circle_parameters: Option<&[CircularPointParameters]>,
        second_circle_parameters: Option<&[CircularPointParameters]>,
    ) -> CurveResult<Option<Classification<RationalBezierIntersectionContacts2>>> {
        for curve in [self, other] {
            if curve.data.lineage.root.circular_conic.get().is_some() {
                continue;
            }
            // Authored and trimmed conics may reach this query without a
            // retained circle certificate. Recognize their support once;
            // only certified recognition may enrich the shared root cache.
            let arc = match policy.strict_predicate_pass(|| {
                crate::arc_bezier::rational_bezier_circular_arc(curve, policy)
            })? {
                Classification::Decided(Some(arc)) => arc,
                Classification::Decided(None) => return Ok(None),
                Classification::Uncertain(reason) => return Ok(declined_orientation(reason)),
            };
            let (implicit, circular) = crate::arc_bezier::circular_conic_provenance(&arc)?;
            let _ = curve
                .data
                .lineage
                .root
                .implicit_quadratic_conic
                .set(implicit);
            let _ = curve.data.lineage.root.circular_conic.set(circular);
        }
        let first = self.data.lineage.root.circular_conic.get().unwrap();
        let second = other.data.lineage.root.circular_conic.get().unwrap();
        let computed_relation;
        let circle_relation = match circle_relation {
            Some(relation) => relation,
            None => {
                computed_relation = circle_relation_from_supports(
                    &first.center,
                    &first.radius_squared,
                    &second.center,
                    &second.radius_squared,
                    policy,
                )?;
                &computed_relation
            }
        };
        let (points, certified_transverse) = match circle_relation {
            CircleCircleRelation::Coincident => return Ok(None),
            CircleCircleRelation::Disjoint => {
                return Ok(Some(Classification::Decided(
                    RationalBezierIntersectionContacts2::NoIntersection,
                )));
            }
            CircleCircleRelation::Tangent { point } => ([Some(point), None], false),
            CircleCircleRelation::Secant {
                first_point,
                second_point,
            } => ([Some(first_point), Some(second_point)], true),
            CircleCircleRelation::Uncertain { reason } => {
                return Ok(Some(Classification::Uncertain(*reason)));
            }
        };
        let mut contacts = Vec::new();
        let strict = policy.strict_counterpart();
        'points: for (point_index, point) in points.into_iter().flatten().enumerate() {
            let rows = [
                first_circle_parameters.and_then(|rows| rows.get(point_index)),
                second_circle_parameters.and_then(|rows| rows.get(point_index)),
            ];
            // A refused row is a failure of preparation, even when
            // the opposite chart can already exclude the point.
            for row in rows.into_iter().flatten() {
                if let Classification::Uncertain(reason) = row
                    && reason.is_resource_failure()
                {
                    return Ok(Some(Classification::Uncertain(*reason)));
                }
            }
            let mut visits = [None, None];
            let mut context = &strict;
            loop {
                let mut unresolved = None;
                for (index, curve) in [self, other].into_iter().enumerate() {
                    if visits[index].is_some() {
                        continue;
                    }
                    // A table contains strict attempts. Repeat only
                    // declined inverses with terminal permission.
                    let row = if context.permits_approximate_512() {
                        None
                    } else {
                        rows[index]
                    };
                    match classification_after_work(curve.circle_visits(point, row, context)?) {
                        Classification::Decided(values) if values.is_empty() => continue 'points,
                        Classification::Decided(values) => visits[index] = Some(values),
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Some(Classification::Uncertain(reason)));
                        }
                        Classification::Uncertain(reason) => {
                            unresolved.get_or_insert(reason);
                        }
                    }
                }
                let Some(reason) = unresolved else { break };
                if !policy.permits_approximate_512() || context.permits_approximate_512() {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
                context = policy;
            }
            let [Some(first_parameters), Some(second_parameters)] = visits else {
                unreachable!("both nonempty parameter sets were decided")
            };
            let Some(pairs) = first_parameters.len().checked_mul(second_parameters.len()) else {
                return Ok(Some(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                )));
            };
            if let Classification::Uncertain(reason) =
                crate::storage::reserve_for_append(&mut contacts, pairs)
            {
                return Ok(Some(Classification::Uncertain(reason)));
            }
            for first_parameter in first_parameters.iter() {
                for second_parameter in second_parameters.iter() {
                    contacts.push(RationalBezierIntersectionContact2 {
                        first_parameter: first_parameter.clone(),
                        second_parameter: second_parameter.clone(),
                        point: CurvePoint2::from(point.clone()),
                        certified_transverse,
                        tangent_cross_sign: None,
                    });
                }
            }
        }
        Ok(Some(RationalBezierIntersectionContacts2::complete(
            contacts,
        )))
    }

    /// Verify each projected parameter pair on the original finite curves. A vanishing
    /// resultant needs separate overlap or shared-component evidence.
    pub(super) fn replay_intersection_candidate_set(
        &self,
        other: &Self,
        candidates: &CurveIntersectionCandidates2<impl AsRef<[BezierParameter2]>>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierIntersectionContacts2>> {
        match candidates {
            CurveIntersectionCandidates2::NoIntersection => Ok(Classification::Decided(
                RationalBezierIntersectionContacts2::NoIntersection,
            )),
            CurveIntersectionCandidates2::DegenerateResultant => {
                match self.image_overlap(other, policy) {
                    Classification::Decided(RationalBezierSharedComponentReplay::Overlap(
                        overlap,
                    )) => self.replay_chart_overlap(other, overlap, policy),
                    Classification::Decided(RationalBezierSharedComponentReplay::Contacts(
                        contacts,
                    )) => {
                        // Endpoint replay is complete only when the shared
                        // component cannot cross itself between the arcs: a
                        // nondegenerate conic is smooth, and otherwise the
                        // union must be injective. Both branches through a
                        // node may lie on different individually injective
                        // arcs.
                        let node_free =
                            decided!(self.has_certified_injective_union(other, true, policy), Ok)
                                || decided!(
                                    optional_predicate(
                                        self.shares_implicit_quadratic_conic(other, policy)
                                    ),
                                    Ok
                                ) == Some(true);
                        if !node_free {
                            return Ok(Classification::Decided(
                                RationalBezierIntersectionContacts2::DegenerateResultant,
                            ));
                        }
                        let mut replayed = decided!(crate::storage::workspace(contacts.len()), Ok);
                        for (first_parameter, second_parameter) in contacts {
                            let point =
                                decided!(self.point_at_classified(&first_parameter, policy), Ok);
                            replayed.push(RationalBezierIntersectionContact2 {
                                first_parameter: BezierParameter2::Exact(first_parameter),
                                second_parameter: BezierParameter2::Exact(second_parameter),
                                point: CurvePoint2::from(point),
                                certified_transverse: false,
                                tangent_cross_sign: None,
                            });
                        }
                        Ok(RationalBezierIntersectionContacts2::complete(replayed))
                    }
                    Classification::Decided(RationalBezierSharedComponentReplay::Unresolved) => {
                        Ok(Classification::Decided(
                            RationalBezierIntersectionContacts2::DegenerateResultant,
                        ))
                    }
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                }
            }
            CurveIntersectionCandidates2::Candidates {
                first_parameters,
                second_parameters,
            } => self.replay_intersection_candidates(
                other,
                first_parameters.as_ref(),
                second_parameters.as_ref(),
                policy,
            ),
        }
    }

    /// Reject only separated certified boxes. An inconclusive geometric
    /// bound still permits projection. A decided candidate set can contain
    /// extraneous roots and does not establish paired affine contacts.
    pub(crate) fn intersection_candidates_classified(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveIntersectionCandidates2>> {
        decided!(decided_after_work(()), Ok);
        // Same-sign control-hull bounds are only a rejection accelerator. An
        // unavailable sign or ordering certificate must fall through to the
        // homogeneous resultant, whose affine replay independently rejects
        // projective poles and out-of-domain roots.
        if decided!(self.certified_bounds_are_disjoint(other, policy), Ok) {
            return Ok(decided_after_work(
                CurveIntersectionCandidates2::NoIntersection,
            ));
        }

        self.intersection_candidates_after_bounds_check(other, policy)
    }

    /// Reject only certified separation. Missing geometric bounds or
    /// undecided overlap permit exact replay. Denied work or storage
    /// stops the query before a fallback can hide the refusal.
    fn certified_bounds_are_disjoint(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<bool> {
        let first = decided!(optional_predicate(self.certified_bounds_classified()));
        let second = decided!(optional_predicate(other.certified_bounds_classified()));
        Aabb2::prove_separation(first, second, policy)
    }

    /// Recognize a shared interval or projectively equal controls first.
    /// Otherwise eliminate in both directions and isolate on the unit domains.
    /// An empty projection excludes contacts. A degenerate projection requires
    /// component replay. Propagate any failed construction or undecided root.
    pub(super) fn intersection_candidates_after_bounds_check(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveIntersectionCandidates2>> {
        crate::policy::classify_result_with_work(|| {
            match self.lineage_overlap(other, policy) {
                Classification::Decided(Some(_)) => {
                    return Ok(Classification::Decided(
                        CurveIntersectionCandidates2::DegenerateResultant,
                    ));
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            for reversed in [false, true] {
                if self.same_projective_control_net(other, reversed, policy) == Some(true) {
                    return Ok(Classification::Decided(
                        CurveIntersectionCandidates2::DegenerateResultant,
                    ));
                }
            }
            let config = CurveIntersectionResultantConfig {
                min_precision: RATIONAL_INTERSECTION_RESULTANT_PRECISION,
                max_resultant_degree: MAX_RATIONAL_INTERSECTION_RESULTANT_DEGREE,
            };
            let first = resultant_rational_parametric_curve_intersection_complete(
                self.homogeneous_power_basis()?,
                other.homogeneous_power_basis()?,
                CurveResultantParameter::First,
                config,
            );
            let second = resultant_rational_parametric_curve_intersection_complete(
                self.homogeneous_power_basis()?,
                other.homogeneous_power_basis()?,
                CurveResultantParameter::Second,
                config,
            );
            let first = decided!(
                resultant_parameter_projection(
                    first,
                    CurveParameterDomain2::new(&CurveParameterRange2::unit(), None),
                    policy,
                )?,
                Ok
            );
            let second = decided!(
                resultant_parameter_projection(
                    second,
                    CurveParameterDomain2::new(&CurveParameterRange2::unit(), None),
                    policy,
                )?,
                Ok
            );
            Ok(Classification::Decided(match (first, second) {
                (ResultantParameterProjection::Empty, _)
                | (_, ResultantParameterProjection::Empty) => {
                    CurveIntersectionCandidates2::NoIntersection
                }
                (ResultantParameterProjection::Degenerate, _)
                | (_, ResultantParameterProjection::Degenerate) => {
                    CurveIntersectionCandidates2::DegenerateResultant
                }
                (
                    ResultantParameterProjection::Parameters(first_parameters)
                    | ResultantParameterProjection::SelectedParameters(first_parameters),
                    ResultantParameterProjection::Parameters(second_parameters)
                    | ResultantParameterProjection::SelectedParameters(second_parameters),
                ) => CurveIntersectionCandidates2::Candidates {
                    first_parameters,
                    second_parameters,
                },
            }))
        })
    }
}

/// Direct kernel clients such as offset replay must see an enclosing
/// refusal even on a hull miss, an identity or a cached injectivity proof.
/// A fresh scope must still recover the complete results.
#[test]
fn rational_shortcuts_preserve_an_enclosing_refusal() {
    use crate::{UncertaintyReason::BudgetExhausted, test_support::weighted_cubic};
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let left = weighted_cubic();
        let right = RationalBezier2::try_new(vec![pt!(8, 0), pt!(9, 0)], vec![r!(1); 2]).unwrap();
        let reversed = left.reversed().unwrap();
        let check_identity = || {
            for (other, orientation) in [
                (&left, CurveOverlapOrientation2::Same),
                (&reversed, CurveOverlapOrientation2::Reversed),
            ] {
                assert!(matches!(
                    left.intersection_context_classified(other, &policy, None, None, None)
                        .unwrap(),
                    Classification::Decided(_)
                ));
                assert_eq!(
                    left.intersection_candidates(other, &policy).unwrap(),
                    CurveIntersectionCandidates2::DegenerateResultant
                );
                let RationalBezierIntersectionContacts2::Overlap(overlap) =
                    left.intersection_contacts(other, &policy).unwrap()
                else {
                    panic!("expected full shared image");
                };
                assert_eq!(overlap.orientation(), orientation);
            }
            assert_eq!(
                left.self_intersection_contacts(&policy).unwrap(),
                RationalBezierIntersectionContacts2::NoIntersection
            );
        };
        check_identity();
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            for other in [&left, &reversed] {
                assert!(matches!(
                    left.intersection_context_classified(other, &policy, None, None, None)
                        .unwrap(),
                    Classification::Uncertain(BudgetExhausted)
                ));
                assert!(matches!(
                    left.intersection_contacts_classified(other, &policy)
                        .unwrap(),
                    Classification::Uncertain(BudgetExhausted)
                ));
                assert!(matches!(
                    left.intersection_candidates_classified(other, &policy)
                        .unwrap(),
                    Classification::Uncertain(BudgetExhausted)
                ));
            }
            assert!(matches!(
                left.intersection_contacts_classified(&right, &policy)
                    .unwrap(),
                Classification::Uncertain(BudgetExhausted)
            ));
            assert!(matches!(
                left.intersection_candidates_classified(&right, &policy)
                    .unwrap(),
                Classification::Uncertain(BudgetExhausted)
            ));
            assert!(matches!(
                left.self_intersection_contacts_classified(&policy).unwrap(),
                Classification::Uncertain(BudgetExhausted)
            ));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(
            left.intersection_contacts(&right, &policy).unwrap(),
            RationalBezierIntersectionContacts2::NoIntersection
        );
        assert_eq!(
            left.intersection_candidates(&right, &policy).unwrap(),
            CurveIntersectionCandidates2::NoIntersection
        );
        check_identity();
    }
}

/// On y=2(2t−1)³(4t−1), both unit roots cross the line. Only
/// t=1/4 is transverse. The signs persist through a negative gauge.
#[test]
fn line_crossings_separate_parity_from_tangency() {
    use crate::test_support::{after_denial, decided, decided_ok};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let line =
            RationalBezier2::try_new(vec![pt!(0, 0), pt!(4, 0)], vec![Real::one(); 2]).unwrap();
        let support = line.exact_linear_parameterization_line().unwrap();
        let source = RationalBezier2::try_new(
            vec![pt!(0, 2), pt!(1, -3), pt!(2, 4), pt!(3, -5), pt!(4, 6)],
            vec![Real::from(-2); 5],
        )
        .unwrap();
        let BezierLineContactRelation::Contacts { contacts } =
            decided(source.relation_to_line_with_contacts(&support, &policy))
        else {
            panic!("two crossings");
        };
        let [simple, triple] = contacts.as_slice() else {
            panic!("two crossings")
        };
        assert_eq!(
            simple.crossing_direction(),
            Some(BezierLineCrossingDirection::PositiveToNegative)
        );
        assert_eq!(
            triple.crossing_direction(),
            Some(BezierLineCrossingDirection::NegativeToPositive)
        );
        let mut sign = source.line_contact_tangent_signs(&support, &policy);
        for len in [5, 4] {
            assert_eq!(
                crate::storage::refuse_workspace_for::<Real, _>(len, || sign(simple).unwrap()),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(decided_ok(sign(simple)), RealSign::Negative);
        after_denial(|| {
            assert_eq!(
                sign(triple).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(decided_ok(sign(triple)), RealSign::Zero);
        let result = source
            .exact_line_image_intersection_contacts(&line, &policy, None)
            .unwrap()
            .unwrap();
        let RationalBezierIntersectionContacts2::Contacts(replayed) = decided(result) else {
            panic!("two replayed contacts")
        };
        assert_eq!(replayed.len(), 2);
        for (contact, t, transverse) in [
            (&replayed[0], r!(1 / 4), true),
            (&replayed[1], r!(1 / 2), false),
        ] {
            assert_eq!(contact.first_parameter().scalar(), Some(&t));
            assert_eq!(contact.second_parameter().scalar(), Some(&t));
            assert_eq!(contact.is_certified_transverse(), transverse);
        }
        assert_eq!(replayed[1].tangent_cross_sign(), Some(RealSign::Zero));
    }
}

/// The unit root of 5(2t²−1)³ is irrational. Its sign transition
/// is positive, but the derivative vanishes by the same defining relation.
#[test]
fn line_crossings_replay_a_selected_triple_root() {
    use crate::test_support::{decided, decided_ok};
    let source = RationalBezier2::try_new(
        vec![
            pt!(0, -5),
            pt!(1, -5),
            pt!(2, -3),
            pt!(3, 1),
            pt!(4, 3),
            pt!(5, -5),
            pt!(6, 5),
        ],
        vec![Real::one(); 7],
    )
    .unwrap();
    let line = LineSeg2::try_new(pt!(0, 0), pt!(6, 0)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let BezierLineContactRelation::Contacts { contacts } =
            decided(source.relation_to_line_with_contacts(&line, &policy))
        else {
            panic!("one crossing");
        };
        let [contact] = contacts.as_slice() else {
            panic!("one crossing")
        };
        assert_eq!(
            contact.crossing_direction(),
            Some(BezierLineCrossingDirection::NegativeToPositive)
        );
        assert_eq!(
            decided_ok(signed_coefficients_at_parameter(
                &[r!(-1), r!(0), r!(2)],
                contact.parameter(),
                &policy
            )),
            RealSign::Zero
        );
        assert_eq!(
            decided_ok(source.line_contact_tangent_signs(&line, &policy)(contact)),
            RealSign::Zero
        );
    }
}
