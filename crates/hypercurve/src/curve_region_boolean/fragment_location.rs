//! Locate split fragments and select their contribution to a Boolean result.
//!
//! Pair incidence must isolate every change of face before a single
//! witness can label an open piece. A shared span instead needs its
//! overlap correspondence and the material on both sides. The first
//! operand owns the result when those sides differ.
//!
//! Geometrically inconclusive probes can try another direction. A refused
//! allocation or exhausted work scope cannot authorize another witness.

use super::*;

#[cfg(test)]
thread_local! {
    /// Restricts retained-point probing to one candidate index, so tests can
    /// replay a probe direction that axis-first ordering would not reach.
    pub(super) static FORCED_PROBE_CANDIDATE: std::cell::Cell<Option<usize>> =
        const { std::cell::Cell::new(None) };
}

impl<'a> CurveRegionBooleanContext<'a> {
    /// Classify an open piece after splitting at all contacts with the other operand.
    /// Polynomial, retained and restricted pieces already carry their trims.
    /// For a native Bézier piece the supplied local range selects the open
    /// interval on the original span. Multiple spans are a topology error.
    /// Refusal of the temporary polynomial fragment box blocks this carrier.
    pub(crate) fn trim_piece_location(
        &self,
        carrier_index: usize,
        curve: &Curve2,
        range: &CurveParameterRange2,
    ) -> ExactCurveResult<RegionPointLocation> {
        if let Some(branch) = curve.polynomial_branch() {
            let fragment = match BezierSplitFragment2::polynomial(branch.clone()) {
                Classification::Decided(fragment) => fragment,
                Classification::Uncertain(reason) => {
                    return Err(self.blocked(carrier_index, reason));
                }
            };
            return self.fragment_location(carrier_index, &fragment);
        }
        if let Some(fragment) = curve.retained_fragment() {
            return self.fragment_location(carrier_index, fragment);
        }
        if let Some(spans) =
            curve.restricted_source_spans(&self.data.policy, CurveOperation2::Subdivision)?
        {
            let [span] = spans else {
                return Err(self.invalid(
                    carrier_index,
                    CurveError::Topology(
                        "a prepared curve trim piece must occupy one source span".into(),
                    ),
                ));
            };
            return self.fragment_location(carrier_index, &span.fragment);
        }
        let spans = curve.native_bezier_fragments_for_operation(
            &self.data.policy,
            CurveOperation2::Subdivision,
        )?;
        let [span] = spans else {
            return Err(self.invalid(
                carrier_index,
                CurveError::Topology(
                    "a prepared curve trim piece must occupy one source span".into(),
                ),
            ));
        };
        let Some((start, end)) = range.as_bezier_parameters() else {
            return Err(self.blocked(carrier_index, UncertaintyReason::Unsupported));
        };
        self.fragment_location(
            carrier_index,
            &BezierSplitFragment2::Materialized {
                start: start.clone(),
                end: end.clone(),
                curve: span.native_curve().clone(),
            },
        )
    }

    /// Locate an open split fragment in the other operand using certified separation or an interior witness.
    /// Complete pair incidence must already split it wherever it could change faces.
    /// Alternate witnesses can resolve geometric ambiguity. Resource refusal
    /// at the interior witness, endpoints or alternate parameters ends the query.
    pub(super) fn fragment_location(
        &self,
        carrier_index: usize,
        fragment: &BezierSplitFragment2,
    ) -> ExactCurveResult<RegionPointLocation> {
        let carrier = &self.data.carriers[carrier_index];
        let (other, other_operand) = match carrier.operand {
            CurveRegionBooleanOperand2::First => {
                (&self.data.second, CurveRegionBooleanOperand2::Second)
            }
            CurveRegionBooleanOperand2::Second => {
                (&self.data.first, CurveRegionBooleanOperand2::First)
            }
        };
        if self.carrier_bounds_are_outside_other_region(carrier_index)? {
            return Ok(RegionPointLocation::Outside);
        }
        let classification = if let BezierSplitFragment2::Polynomial(branch) = fragment {
            // Complete pair replay makes this open fragment one face. Keep
            // its selected interior point in the original source chart;
            // requiring two represented coordinates would lose that witness.
            let range = branch.parameter_range();
            let parameter = match range
                .start()
                .strict_scalar_between_ordered(range.end(), &self.data.policy)
                .map_err(|cause| self.invalid(carrier_index, cause))?
            {
                Classification::Decided(parameter) => CurveParameter2::from(parameter),
                Classification::Uncertain(reason) => {
                    return Err(self.blocked(carrier_index, reason));
                }
            };
            let point =
                Curve2::from_polynomial_branch((**branch).clone(), CurveOperation2::Boolean)?
                    .point_at_with_policy(&parameter, &self.data.policy)?
                    .into_value();
            self.classify_point_evidence_off_boundary(carrier_index, point, other_operand)?
        } else if let BezierSplitFragment2::AlgebraicChord(chord) = fragment {
            {
                // Complete pair replay guarantees that an open split fragment
                // cannot change faces. Its interior support point is the
                // authoritative face witness; endpoints can coincide with
                // contacts or retained overlaps and are only a fallback when
                // that interior representation is unavailable.
                let classify_interior = || {
                    let representative = chord
                        .representative_point(&self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?;
                    let classification = match representative {
                        Classification::Decided(point) => self
                            .classify_point_evidence_off_boundary(
                                carrier_index,
                                point,
                                other_operand,
                            )?,
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    };
                    Ok(classification)
                };
                let interior_classification = classify_interior()?;
                if let Classification::Uncertain(reason) = interior_classification {
                    self.retryable_witness_reason(carrier_index, reason)?;
                }
                if let Classification::Decided(
                    location @ (RegionPointLocation::Inside | RegionPointLocation::Outside),
                ) = interior_classification
                {
                    return Ok(location);
                }
                let endpoint_classification =
                    self.classify_chord_endpoint_off_other_boundary(carrier_index, chord, other)?;
                if let Some(
                    classification @ Classification::Decided(
                        RegionPointLocation::Inside | RegionPointLocation::Outside,
                    ),
                ) = endpoint_classification
                {
                    classification
                } else {
                    let endpoint_reason = match endpoint_classification {
                        Some(Classification::Uncertain(reason)) => Some(reason),
                        Some(Classification::Decided(RegionPointLocation::Boundary))
                        | Some(Classification::Decided(
                            RegionPointLocation::Inside | RegionPointLocation::Outside,
                        ))
                        | None => None,
                    };
                    match interior_classification {
                        Classification::Decided(
                            location @ (RegionPointLocation::Inside | RegionPointLocation::Outside),
                        ) => Classification::Decided(location),
                        Classification::Decided(RegionPointLocation::Boundary) => {
                            Classification::Uncertain(UncertaintyReason::Boundary)
                        }
                        Classification::Uncertain(UncertaintyReason::Unsupported) => {
                            Classification::Uncertain(
                                endpoint_reason.unwrap_or(UncertaintyReason::Unsupported),
                            )
                        }
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    }
                }
            }
        } else if let BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) = fragment {
            let parameter = match fragment
                .representative_parameter()
                .map_err(|cause| self.invalid(carrier_index, cause))?
            {
                Classification::Decided(parameter) => parameter,
                Classification::Uncertain(reason) => {
                    return Err(self.blocked(carrier_index, reason));
                }
            };
            let point = match fragment
                .semicircle()
                .point_evidence_at(&parameter, &self.data.policy)
                .map_err(|cause| self.invalid(carrier_index, cause))?
            {
                Classification::Decided(point) => point,
                Classification::Uncertain(reason) => {
                    return Err(self.blocked(carrier_index, reason));
                }
            };
            self.classify_point_evidence_off_boundary(carrier_index, point, other_operand)?
        } else if let BezierSplitFragment2::SelectedFiber(fragment) = fragment {
            let representative = match fragment
                .representative_point(&self.data.policy)
                .map_err(|cause| self.invalid(carrier_index, cause))?
            {
                Classification::Decided(point) => point,
                Classification::Uncertain(reason) => {
                    return Err(self.blocked(carrier_index, reason));
                }
            };
            self.classify_point_evidence_off_boundary(
                carrier_index,
                representative.into(),
                other_operand,
            )?
        } else {
            let (parameter, representative) =
                self.fragment_representative(carrier_index, fragment)?;
            let classification = self.classify_point_evidence_off_boundary(
                carrier_index,
                representative.into(),
                other_operand,
            )?;
            if let Classification::Uncertain(reason) = classification {
                self.retryable_witness_reason(carrier_index, reason)?;
            }
            if matches!(
                classification,
                Classification::Decided(RegionPointLocation::Inside | RegionPointLocation::Outside)
            ) {
                classification
            } else {
                // A symmetric interior witness can land on a tangent or
                // shared-boundary event even though the open arrangement
                // fragment lies in one face. Complete pair replay guarantees
                // that its face cannot change between split events, so probe
                // exact scalar witnesses on both sides before propagating a
                // boundary ambiguity.
                let Some((start, end)) = fragment_range(fragment) else {
                    return Err(self.blocked(carrier_index, UncertaintyReason::Unsupported));
                };
                let middle = BezierParameter2::Exact(parameter);
                let mut decided = None;
                for (left, right) in [(start, &middle), (&middle, end)] {
                    let witness = match left
                        .strict_scalar_between_ordered(right, &self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?
                    {
                        Classification::Decided(witness) => witness,
                        Classification::Uncertain(reason) => {
                            self.retryable_witness_reason(carrier_index, reason)?;
                            continue;
                        }
                    };
                    let point = match carrier
                        .geometry
                        .point_at(&witness, &self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?
                    {
                        Classification::Decided(point) => point,
                        Classification::Uncertain(reason) => {
                            self.retryable_witness_reason(carrier_index, reason)?;
                            continue;
                        }
                    };
                    match self.classify_point_evidence_off_boundary(
                        carrier_index,
                        point.into(),
                        other_operand,
                    )? {
                        Classification::Decided(
                            location @ (RegionPointLocation::Inside | RegionPointLocation::Outside),
                        ) => match decided {
                            Some(previous) if previous != location => {
                                return Err(self.invalid(
                                    carrier_index,
                                    CurveError::Topology(
                                        "one split carrier fragment crossed two Boolean faces"
                                            .into(),
                                    ),
                                ));
                            }
                            Some(_) => {}
                            None => decided = Some(location),
                        },
                        Classification::Decided(RegionPointLocation::Boundary) => {}
                        Classification::Uncertain(reason) => {
                            self.retryable_witness_reason(carrier_index, reason)?;
                        }
                    }
                }
                decided.map_or(classification, Classification::Decided)
            }
        };
        match classification {
            Classification::Decided(location) => Ok(location),
            Classification::Uncertain(reason) => Err(self.blocked(carrier_index, reason)),
        }
    }

    /// Use an endpoint off the other boundary to locate a split chord. A retained endpoint box
    /// can supply a representative only after every opposite boundary enclosure is disjoint.
    /// Propagate storage or work refusal before trying the next box or endpoint.
    pub(super) fn classify_chord_endpoint_off_other_boundary(
        &self,
        carrier_index: usize,
        chord: &crate::BezierAlgebraicChord2,
        other_region: &CurveRegion2,
    ) -> ExactCurveResult<Option<Classification<RegionPointLocation>>> {
        let mut last_reason = None;
        for endpoint in [chord.start(), chord.end()] {
            let direct = match endpoint {
                CurvePoint2(CurvePointData2::Exact(point)) => Some(
                    other_region
                        .classify_point_raw(point, &self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?,
                ),
                CurvePoint2(CurvePointData2::Algebraic(point)) => Some(
                    other_region
                        .classify_algebraic_point_raw(point, &self.data.policy)
                        .map_err(|cause| self.invalid(carrier_index, cause))?,
                ),
                CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
                | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
                | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
                | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
                | CurvePoint2(CurvePointData2::AnalyticParallel(_))
                | CurvePoint2(
                    CurvePointData2::Similarity(_)
                    | CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_),
                ) => None,
            };
            if let Some(classification) = direct {
                match classification {
                    Classification::Decided(
                        location @ (RegionPointLocation::Inside | RegionPointLocation::Outside),
                    ) => return Ok(Some(Classification::Decided(location))),
                    Classification::Decided(RegionPointLocation::Boundary) => {
                        last_reason = Some(UncertaintyReason::Boundary);
                    }
                    Classification::Uncertain(reason) => {
                        last_reason = Some(self.retryable_witness_reason(carrier_index, reason)?)
                    }
                }
                continue;
            }
            for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
                let bounds = match endpoint {
                    CurvePoint2(CurvePointData2::RationalImage(point)) => {
                        point.bounds(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::Polynomial(point)) => {
                        point.bounds(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::Endpoint(point)) => {
                        point.bounds(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => {
                        point.conservative_bounds_refined(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) => {
                        point.conservative_bounds_refined(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) => {
                        point.conservative_bounds_refined(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::AlgebraicChordParallel(point)) => {
                        point.conservative_bounds_refined(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::AnalyticParallel(point)) => {
                        point.conservative_bounds_refined(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::Similarity(point)) => {
                        point.conservative_bounds_refined(refinement_steps, &self.data.policy)
                    }
                    CurvePoint2(CurvePointData2::Exact(_))
                    | CurvePoint2(CurvePointData2::Algebraic(_)) => unreachable!(),
                };
                let bounds = match bounds {
                    Classification::Decided(bounds) => bounds,
                    Classification::Uncertain(reason) => {
                        self.retryable_witness_reason(carrier_index, reason)?;
                        continue;
                    }
                };
                let mut separated_from_boundary = true;
                for boundary in &self.data.carriers {
                    if boundary.operand == self.data.carriers[carrier_index].operand {
                        continue;
                    }
                    let overlap = match boundary.coarse_bounds(&self.data.policy) {
                        Classification::Decided(boundary_bounds) => {
                            bounds.overlaps_with_policy(boundary_bounds, &self.data.policy)
                        }
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    };
                    if let Classification::Uncertain(reason) = overlap {
                        self.retryable_witness_reason(carrier_index, reason)?;
                    }
                    if overlap != Classification::Decided(false) {
                        separated_from_boundary = false;
                        break;
                    }
                }
                if !separated_from_boundary {
                    continue;
                }
                let two = Real::from(2_i8);
                let representative = crate::Point2::new(
                    ((bounds.min().x() + bounds.max().x()) / &two)
                        .map_err(|cause| self.invalid(carrier_index, cause.into()))?,
                    ((bounds.min().y() + bounds.max().y()) / &two)
                        .map_err(|cause| self.invalid(carrier_index, cause.into()))?,
                );
                let classification = other_region
                    .classify_point_raw(&representative, &self.data.policy)
                    .map_err(|cause| self.invalid(carrier_index, cause))?;
                match classification {
                    Classification::Decided(
                        location @ (RegionPointLocation::Inside | RegionPointLocation::Outside),
                    ) => return Ok(Some(Classification::Decided(location))),
                    Classification::Decided(RegionPointLocation::Boundary) => {
                        last_reason = Some(UncertaintyReason::Boundary);
                    }
                    Classification::Uncertain(reason) => {
                        last_reason = Some(self.retryable_witness_reason(carrier_index, reason)?)
                    }
                }
                break;
            }
        }
        Ok(last_reason.map(Classification::Uncertain))
    }

    /// Borrow the lazy cache for one operand (first at slot zero).
    /// Bounds and strict native queries share the same allocation. A failed
    /// first attempt leaves nothing to reuse. Concurrent initializers keep
    /// the first published cache and drop any redundant allocation.
    fn operand_bounds(&self, slot: usize) -> Classification<&RegionOperandBounds<'a>> {
        let cell = &self.data.operand_bounds[slot];
        if let Some(bounds) = cell.get() {
            return crate::policy::decided_after_work(bounds);
        }
        let bounds = decided!(crate::policy::classify_with_work(|| {
            storage::boxed(RegionOperandBounds::default())
        }));
        let _ = cell.set(bounds);
        Classification::Decided(cell.get().expect("a complete operand cache was installed"))
    }

    /// Try direct and ray classification, then probe with the original selected point.
    /// Only unbudgeted strict Cartesian queries share a prepared native
    /// classifier. A resource failure at any stage stops the search.
    /// The caller supplies the operand containing the boundary, which
    /// can differ from the carrier that supplied the witness.
    pub(super) fn classify_point_evidence_off_boundary(
        &self,
        owner_carrier_index: usize,
        point: CurvePoint2,
        boundary_operand: CurveRegionBooleanOperand2,
    ) -> ExactCurveResult<Classification<RegionPointLocation>> {
        #[cfg(test)]
        if let Some(reason) = certified_successor_tests::INJECTED_LOCATION_FAILURE.take() {
            return Ok(Classification::Uncertain(reason));
        }
        let (boundary_region, slot) = match boundary_operand {
            CurveRegionBooleanOperand2::First => (self.data.first, 0),
            CurveRegionBooleanOperand2::Second => (self.data.second, 1),
        };
        let direct = match &point {
            CurvePoint2(CurvePointData2::Exact(point)) => Some(
                boundary_region
                    .classify_point_using_native(point, &self.data.policy, |region| {
                        let policy = &self.data.policy;
                        if *policy != CurveContext::STRICT
                            || policy.has_bounded_exact_predicate_budget()
                            || hypersolve::work_budget::is_active()
                        {
                            return region.classify_point(point, policy);
                        }
                        let bounds = decided!(self.operand_bounds(slot));
                        match bounds.native_query.get_or_try_init(|| {
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "boolean-native-query",
                                "prepare",
                            );
                            match crate::prepared::RegionQuery2::from_region(region, policy) {
                                Classification::Decided(query) => crate::storage::share(query)
                                    .map_err(|_| UncertaintyReason::StorageUnavailable),
                                Classification::Uncertain(reason) => Err(reason),
                            }
                        }) {
                            Ok(query) => query.classify_point(point, policy),
                            Err(reason) => Classification::Uncertain(reason),
                        }
                    })
                    .map_err(|cause| self.invalid(owner_carrier_index, cause))?,
            ),
            CurvePoint2(CurvePointData2::Algebraic(point)) => Some(
                boundary_region
                    .classify_algebraic_point_off_boundary_raw(point, &self.data.policy)
                    .map_err(|cause| self.invalid(owner_carrier_index, cause))?,
            ),
            CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
            | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
            | CurvePoint2(CurvePointData2::AnalyticParallel(_))
            | CurvePoint2(
                CurvePointData2::Similarity(_)
                | CurvePointData2::Endpoint(_)
                | CurvePointData2::Polynomial(_)
                | CurvePointData2::RationalImage(_),
            ) => None,
        };
        match direct {
            Some(decided @ Classification::Decided(_)) => Ok(decided),
            Some(result) if result.is_resource_failure() => Ok(result),
            Some(Classification::Uncertain(_)) | None => {
                match boundary_region
                    .classify_point_evidence_by_ray(&point, &self.data.policy)
                    .map_err(|cause| self.invalid(owner_carrier_index, cause))?
                {
                    decided @ Classification::Decided(_) => Ok(decided),
                    result if result.is_resource_failure() => Ok(result),
                    Classification::Uncertain(_) => self
                        .classify_retained_point_off_boundary_by_probe(
                            owner_carrier_index,
                            point,
                            boundary_operand,
                            RetainedPointProbeClassification::FilledRegion,
                        ),
                }
            }
        }
    }

    /// Classifies retained multi-field point evidence without materializing a
    /// rounded coordinate pair.
    ///
    /// An exact point outside a certified outer box is joined to the target
    /// by one retained algebraic chord. Complete pair replay against the
    /// selected operand then identifies the last transverse boundary crossing.
    /// The boundary's certified filled side determines which face contains the
    /// target. Loop parity instead groups crossings at equal probe parameters.
    /// Polynomial boundaries first try four axis directions using a represented
    /// target coordinate. Other boundaries try the four corners and `2n+1`
    /// points on an exterior line first, where `n` is the carrier count.
    /// If every direction is degenerate or undecidable the result is uncertain.
    /// Work or storage refusal ends both direction and policy retries.
    pub(super) fn classify_retained_point_off_boundary_by_probe(
        &self,
        owner_carrier_index: usize,
        point: CurvePoint2,
        boundary_operand: CurveRegionBooleanOperand2,
        classification_kind: RetainedPointProbeClassification,
    ) -> ExactCurveResult<Classification<RegionPointLocation>> {
        // A terminal equality on one unlucky probe direction must not preempt
        // another direction that has a strict separation proof. Exhaust the
        // complete finite probe set with terminals suppressed, then replay it
        // under APPROXIMATE_512 only when every strict direction is blocked.
        if self.data.policy.permits_approximate_512() {
            match self.data.policy.strict_predicate_pass(|| {
                self.classify_retained_point_off_boundary_by_probe_once(
                    owner_carrier_index,
                    point.clone(),
                    boundary_operand,
                    classification_kind,
                )
            }) {
                Ok(decided @ Classification::Decided(_)) => return Ok(decided),
                Ok(result) if result.is_resource_failure() => return Ok(result),
                Ok(Classification::Uncertain(_)) => {}
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() => {}
                Err(error) => return Err(error),
            }
        }
        self.classify_retained_point_off_boundary_by_probe_once(
            owner_carrier_index,
            point,
            boundary_operand,
            classification_kind,
        )
    }

    /// Test the selected graph incidence, then try finite exterior chords. Each usable probe
    /// needs complete incidence and exact crossing order for the requested face or parity decision.
    /// A contact at the target establishes boundary membership. Elsewhere,
    /// an uncertified transverse sign disqualifies the direction. Group
    /// equal parameters for a simple loop, or use the last contact's
    /// material side for a filled region. An empty carrier slice is outside
    /// only while work is still permitted.
    pub(super) fn classify_retained_point_off_boundary_by_probe_once(
        &self,
        owner_carrier_index: usize,
        point: CurvePoint2,
        boundary_operand: CurveRegionBooleanOperand2,
        classification_kind: RetainedPointProbeClassification,
    ) -> ExactCurveResult<Classification<RegionPointLocation>> {
        decided!(crate::policy::poll_work(), Ok);
        let boundary_region = match boundary_operand {
            CurveRegionBooleanOperand2::First => self.data.first,
            CurveRegionBooleanOperand2::Second => self.data.second,
        };
        // Every context stores the first operand's carriers before the second.
        // Borrow that existing partition so repeated queries also reuse its
        // retained bounds and injectivity facts.
        let boundary_carriers = match boundary_operand {
            CurveRegionBooleanOperand2::First => {
                &self.data.carriers[..self.data.first_carrier_count]
            }
            CurveRegionBooleanOperand2::Second => {
                &self.data.carriers[self.data.first_carrier_count..]
            }
        };
        if boundary_carriers.is_empty() {
            return Ok(Classification::Decided(RegionPointLocation::Outside));
        }

        // A selected graph point already retains its source incidence. Reuse
        // that authority before constructing an unrelated chord to the point.
        // Failure to prove incidence does not classify the point as outside.
        for carrier in boundary_carriers {
            let CurveSupport2::Polynomial(branch) = &carrier.geometry else {
                continue;
            };
            let parameter = match branch.point_parameter(&point, &self.data.policy) {
                Ok(parameter) => parameter,
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::Unsupported =>
                {
                    continue;
                }
                Err(error) => return Err(error.with_operation(CurveOperation2::Classification)),
            };
            if let Some(parameter) = parameter
                && parameter_in_carrier(&parameter, carrier, &self.data.policy)?
            {
                return Ok(Classification::Decided(RegionPointLocation::Boundary));
            }
        }

        let mut last_reason = UncertaintyReason::Unsupported;
        let outer_bounds = decided!(
            retained_probe_outer_bounds(boundary_carriers, &self.data.policy),
            Ok
        );
        let fallback_count = boundary_carriers.len().saturating_mul(2).saturating_add(1);
        let ordinary_candidates = fallback_count.saturating_add(4);
        let prefer_axis_probes = boundary_carriers
            .iter()
            .any(|carrier| matches!(&carrier.geometry, CurveSupport2::Polynomial(_)));
        #[cfg(test)]
        let forced_candidate = FORCED_PROBE_CANDIDATE.with(std::cell::Cell::get);
        for candidate_index in 0..ordinary_candidates.saturating_add(4) {
            // Polynomial sections can reuse an already represented coordinate
            // without adjoining both selected endpoint coordinates. Try those
            // axis supports before the general selected-chord solver, retaining
            // every oblique candidate when the axis probes are unavailable or
            // degenerate. Other families keep their existing probe order.
            let candidate_index = if prefer_axis_probes {
                if candidate_index < 4 {
                    ordinary_candidates.saturating_add(candidate_index)
                } else {
                    candidate_index - 4
                }
            } else {
                candidate_index
            };
            #[cfg(test)]
            if forced_candidate.is_some_and(|forced| forced != candidate_index) {
                continue;
            }
            let outside = if candidate_index < ordinary_candidates {
                retained_probe_exterior_candidate(&outer_bounds, candidate_index)
            } else {
                match retained_probe_axis_candidate(
                    &point,
                    &outer_bounds,
                    candidate_index - ordinary_candidates,
                    &self.data.policy,
                )
                .map_err(|cause| self.invalid(owner_carrier_index, cause))?
                {
                    Classification::Decided(candidate) => candidate,
                    Classification::Uncertain(reason) => {
                        last_reason = self.retryable_witness_reason(owner_carrier_index, reason)?;
                        continue;
                    }
                }
            };
            let Some(outside) = outside else {
                continue;
            };
            let probe = match crate::BezierAlgebraicChord2::try_new(
                CurvePoint2::from(outside),
                point.clone(),
                &self.data.policy,
            ) {
                Ok(Classification::Decided(probe)) => probe,
                Ok(Classification::Uncertain(reason)) => {
                    last_reason = self.retryable_witness_reason(owner_carrier_index, reason)?;
                    continue;
                }
                // This candidate lies strictly outside the certified boundary
                // enclosure. Coincidence with it already locates the target;
                // a zero-length probe needs no intersections or winding replay.
                Err(CurveError::ZeroLengthLine) => {
                    return Ok(Classification::Decided(RegionPointLocation::Outside));
                }
                Err(cause) => return Err(self.invalid(owner_carrier_index, cause)),
            };
            let probe_end = CurveParameter2::from_algebraic_chord(probe.end_parameter());
            let evidence = match self.intersect_algebraic_probe_carriers(
                probe,
                boundary_region,
                boundary_carriers,
                None,
            ) {
                Ok(evidence) => evidence,
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() =>
                {
                    last_reason = blocker.reason();
                    continue;
                }
                Err(error) => return Err(error),
            };
            if let Some(reason) = evidence.probe_obstruction() {
                last_reason = self.retryable_witness_reason(owner_carrier_index, reason)?;
                continue;
            }

            // Any contact at the probe endpoint proves that the target itself
            // lies on the boundary, including a nontransverse endpoint touch.
            let mut endpoint_is_boundary = false;
            let mut comparison_blocked = false;
            for contact in evidence.contacts() {
                match contact
                    .first_parameter()
                    .cmp_by_refinement(&probe_end, &self.data.policy)
                    .map_err(|cause| self.invalid(owner_carrier_index, cause))?
                {
                    Classification::Decided(Ordering::Equal) => {
                        endpoint_is_boundary = true;
                        break;
                    }
                    Classification::Decided(Ordering::Less) => {}
                    Classification::Decided(Ordering::Greater) => {
                        return Err(self.invalid(
                            owner_carrier_index,
                            CurveError::Topology(
                                "an exterior classification probe retained a contact past its endpoint"
                                    .into(),
                            ),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        last_reason = self.retryable_witness_reason(owner_carrier_index, reason)?;
                        comparison_blocked = true;
                        break;
                    }
                }
            }
            if endpoint_is_boundary {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "retained-point-probe",
                    "endpoint-boundary",
                );
                return Ok(Classification::Decided(RegionPointLocation::Boundary));
            }
            if comparison_blocked {
                continue;
            }
            // A zero or unavailable tangent determinant does not prove that
            // the probe stays on one side. This includes chart endpoints and
            // odd-order tangencies. The target-boundary case was handled above;
            // every other such contact requires another exterior direction.
            if evidence
                .contacts()
                .iter()
                .any(|contact| !contact.is_certified_transverse())
            {
                last_reason = UncertaintyReason::Boundary;
                continue;
            }

            // Each transverse contact contributes at most one crossing.
            // Stop before sorting or selecting a side if the row is refused.
            let mut crossings = decided!(
                crate::policy::classification_after_work(storage::workspace(
                    evidence.contacts().len()
                )),
                Ok
            );
            let mut ambiguous = false;
            for contact in evidence.contacts() {
                // An unresolved or stationary contact can still cross the
                // boundary. Without certified contact order, choose a new probe.
                if !contact.is_certified_transverse() {
                    last_reason = UncertaintyReason::Boundary;
                    ambiguous = true;
                    break;
                }
                let Some(mut cross_is_positive) = contact.evidence.tangent_cross_is_positive()
                else {
                    last_reason = UncertaintyReason::Predicate;
                    ambiguous = true;
                    break;
                };
                let Some(boundary_index) = contact.second().carrier_index().checked_sub(1) else {
                    return Err(self.invalid(
                        owner_carrier_index,
                        CurveError::Topology(
                            "an exterior classification contact resolved to its probe carrier"
                                .into(),
                        ),
                    ));
                };
                let Some(boundary) = boundary_carriers.get(boundary_index) else {
                    return Err(self.invalid(
                        owner_carrier_index,
                        CurveError::Topology(
                            "an exterior classification contact lost its boundary carrier".into(),
                        ),
                    ));
                };
                cross_is_positive ^= boundary.reversed;
                crossings.push((
                    contact.first_parameter(),
                    cross_is_positive,
                    boundary.loop_index,
                ));
            }
            if ambiguous {
                continue;
            }
            match classification_kind {
                RetainedPointProbeClassification::FilledRegion => {
                    // Direct point classification, boundary incidence and an
                    // exterior probe with no crossings need no orientation
                    // theorem. Request cached filled sides only for this
                    // retained-point face decision.
                    let filled_sides = if crossings.is_empty() {
                        &[][..]
                    } else {
                        decided!(
                            boundary_region
                                .filled_side_is_left_raw(&self.data.policy)
                                .map_err(|cause| self.invalid(owner_carrier_index, cause))?,
                            Ok
                        )
                    };
                    let mut last_contact = None::<(&CurveParameter2, RegionPointLocation)>;
                    for (parameter, cross_is_positive, loop_index) in crossings {
                        let Some(&filled_side_is_left) = filled_sides.get(loop_index) else {
                            return Err(self.invalid(
                                owner_carrier_index,
                                CurveError::Topology(
                                    "an exterior classification contact lost its loop filled side"
                                        .into(),
                                ),
                            ));
                        };
                        let target_is_left_of_boundary = !cross_is_positive;
                        let location = if target_is_left_of_boundary == filled_side_is_left {
                            RegionPointLocation::Inside
                        } else {
                            RegionPointLocation::Outside
                        };
                        let replace = match last_contact {
                            None => true,
                            Some((previous_parameter, previous_location)) => match parameter
                                .cmp_by_refinement(previous_parameter, &self.data.policy)
                                .map_err(|cause| self.invalid(owner_carrier_index, cause))?
                            {
                                Classification::Decided(Ordering::Greater) => true,
                                Classification::Decided(Ordering::Less) => false,
                                Classification::Decided(Ordering::Equal)
                                    if previous_location == location =>
                                {
                                    false
                                }
                                Classification::Decided(Ordering::Equal) => {
                                    last_reason = UncertaintyReason::Boundary;
                                    ambiguous = true;
                                    break;
                                }
                                Classification::Uncertain(reason) => {
                                    last_reason =
                                        self.retryable_witness_reason(owner_carrier_index, reason)?;
                                    ambiguous = true;
                                    break;
                                }
                            },
                        };
                        if replace {
                            last_contact = Some((parameter, location));
                        }
                    }
                    if ambiguous {
                        continue;
                    }
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "retained-point-probe",
                        match last_contact {
                            Some((_, RegionPointLocation::Inside)) => "inside",
                            Some((_, RegionPointLocation::Outside)) | None => "outside",
                            Some((_, RegionPointLocation::Boundary)) => unreachable!(),
                        },
                    );
                    return Ok(Classification::Decided(
                        last_contact.map_or(RegionPointLocation::Outside, |(_, location)| location),
                    ));
                }
                RetainedPointProbeClassification::LoopParity => {
                    for index in 1..crossings.len() {
                        let mut cursor = index;
                        while cursor > 0 {
                            match crossings[cursor]
                                .0
                                .cmp_by_refinement(crossings[cursor - 1].0, &self.data.policy)
                                .map_err(|cause| self.invalid(owner_carrier_index, cause))?
                            {
                                Classification::Decided(Ordering::Less) => {
                                    crossings.swap(cursor, cursor - 1);
                                    cursor -= 1;
                                }
                                Classification::Decided(Ordering::Equal | Ordering::Greater) => {
                                    break;
                                }
                                Classification::Uncertain(reason) => {
                                    last_reason =
                                        self.retryable_witness_reason(owner_carrier_index, reason)?;
                                    ambiguous = true;
                                    break;
                                }
                            }
                        }
                        if ambiguous {
                            break;
                        }
                    }
                    if ambiguous {
                        continue;
                    }

                    let mut inside = false;
                    let mut group_start = 0_usize;
                    while group_start < crossings.len() {
                        let mut group_end = group_start + 1;
                        while group_end < crossings.len() {
                            match crossings[group_end]
                                .0
                                .cmp_by_refinement(crossings[group_start].0, &self.data.policy)
                                .map_err(|cause| self.invalid(owner_carrier_index, cause))?
                            {
                                Classification::Decided(Ordering::Equal) => group_end += 1,
                                Classification::Decided(Ordering::Greater) => break,
                                Classification::Decided(Ordering::Less) => {
                                    return Err(self.invalid(
                                        owner_carrier_index,
                                        CurveError::Topology(
                                            "retained loop probe crossings lost exact order".into(),
                                        ),
                                    ));
                                }
                                Classification::Uncertain(reason) => {
                                    last_reason =
                                        self.retryable_witness_reason(owner_carrier_index, reason)?;
                                    ambiguous = true;
                                    break;
                                }
                            }
                        }
                        if ambiguous {
                            break;
                        }
                        let group = &crossings[group_start..group_end];
                        if group.len() > 2 {
                            last_reason = UncertaintyReason::Boundary;
                            ambiguous = true;
                            break;
                        }
                        let has_positive = group.iter().any(|(_, positive, _)| *positive);
                        let has_negative = group.iter().any(|(_, positive, _)| !*positive);
                        // A single transverse image, or the same oriented
                        // tangent on both sides of a split vertex, crosses the
                        // loop once. Opposite vertex tangents are a touch and
                        // leave parity unchanged.
                        if !(has_positive && has_negative) {
                            inside = !inside;
                        }
                        group_start = group_end;
                    }
                    if ambiguous {
                        continue;
                    }
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "retained-loop-parity-probe",
                        if inside { "inside" } else { "outside" },
                    );
                    return Ok(Classification::Decided(if inside {
                        RegionPointLocation::Inside
                    } else {
                        RegionPointLocation::Outside
                    }));
                }
            }
        }

        Ok(Classification::Uncertain(last_reason))
    }

    /// Prove a carrier disjoint from the other operand’s bounds using cached strict enclosures.
    /// An inconclusive comparison leaves classification to the point and arrangement predicates.
    /// Stop on resource refusal before publishing an incomplete union or trying finer boxes.
    pub(super) fn carrier_bounds_are_outside_other_region(
        &self,
        carrier_index: usize,
    ) -> ExactCurveResult<bool> {
        // This entire path is an optional fragment-classification shortcut.
        // If exact bounds cannot separate the operands, the authoritative
        // point/region classifier below must get the decision.
        self.data.policy.strict_predicate_pass(|| {
            let carrier = &self.data.carriers[carrier_index];
            let other_operand = match carrier.operand {
                CurveRegionBooleanOperand2::First => 1,
                CurveRegionBooleanOperand2::Second => 0,
            };
            // Each operand/refinement owns one lazy envelope. Rebuilding this
            // union for every fragment is another Cartesian scan, even after
            // the pair broad phase has discarded all distant components.
            let other_bounds = ExactCurveError::decided_for(
                CurveOperation2::Boolean,
                carrier.family,
                self.operand_bounds(other_operand),
            )?;
            // When both sides' envelopes are exact at level zero, refined
            // levels repeat the same boxes; this optional shortcut stops there.
            let invariant = carrier_bounds_refinement_invariant(carrier)
                && *other_bounds.refinement_invariant.get_or_init(|| {
                    self.data
                        .carriers
                        .iter()
                        .filter(|other| other.operand != carrier.operand)
                        .all(carrier_bounds_refinement_invariant)
                });
            'levels: for (level, steps) in CARRIER_BOUND_REFINEMENTS.into_iter().enumerate() {
                let Some(carrier_bounds) = carrier.optional_bounds(steps, &self.data.policy)?
                else {
                    continue;
                };
                let cell = &other_bounds.refinements[level];
                let envelope = if let Some(bounds) = cell.get() {
                    bounds
                } else {
                    let mut accumulated = None::<Aabb2>;
                    for other in &self.data.carriers {
                        if other.operand == carrier.operand {
                            continue;
                        }
                        let Some(bounds) = other.optional_bounds(steps, &self.data.policy)? else {
                            continue 'levels;
                        };
                        accumulated = Some(match accumulated {
                            None => bounds,
                            Some(previous) => {
                                match crate::policy::optional_predicate(previous.union(&bounds)) {
                                    Classification::Decided(Some(bounds)) => bounds,
                                    Classification::Decided(None) => continue 'levels,
                                    Classification::Uncertain(reason) => {
                                        return Err(self.blocked(carrier_index, reason));
                                    }
                                }
                            }
                        });
                    }
                    let _ = cell.set(accumulated);
                    cell.get().expect("the exact operand envelope was retained")
                };
                let Some(envelope) = envelope else {
                    return Ok(true);
                };
                match crate::policy::optional_predicate(
                    carrier_bounds.overlaps_with_policy(envelope, &self.data.policy),
                ) {
                    Classification::Decided(Some(false)) => return Ok(true),
                    Classification::Decided(_) if invariant => break,
                    Classification::Decided(_) => {}
                    Classification::Uncertain(reason) => {
                        return Err(self.blocked(carrier_index, reason));
                    }
                }
            }
            Ok(false)
        })
    }

    /// Select a strict interior source parameter and evaluate its point on the carrier.
    pub(super) fn fragment_representative(
        &self,
        carrier_index: usize,
        fragment: &BezierSplitFragment2,
    ) -> ExactCurveResult<(crate::Real, crate::Point2)> {
        let carrier = &self.data.carriers[carrier_index];
        let Some((start, end)) = fragment_range(fragment) else {
            return Err(self.blocked(carrier_index, UncertaintyReason::Unsupported));
        };
        let parameter = match start
            .strict_scalar_between_ordered(end, &self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?
        {
            Classification::Decided(parameter) => parameter,
            Classification::Uncertain(reason) => {
                return Err(self.blocked(carrier_index, reason));
            }
        };
        let representative = match carrier
            .geometry
            .point_at(&parameter, &self.data.policy)
            .map_err(|cause| self.invalid(carrier_index, cause))?
        {
            Classification::Decided(point) => point,
            Classification::Uncertain(reason) => {
                return Err(self.blocked(carrier_index, reason));
            }
        };
        Ok((parameter, representative))
    }

    /// Apply the Boolean operation on each side of a split fragment, resolving boundary ownership by overlap.
    pub(super) fn fragment_action(
        &self,
        carrier_index: usize,
        fragment: &BezierSplitFragment2,
        location: RegionPointLocation,
        overlaps: &[CarrierOverlap],
        operation: BooleanOp,
    ) -> ExactCurveResult<RegionFragmentAction> {
        let carrier = &self.data.carriers[carrier_index];
        match location {
            RegionPointLocation::Inside => Ok(action_for_sides(
                operation,
                carrier.operand,
                carrier.filled_side_is_left,
                true,
            )),
            RegionPointLocation::Outside => Ok(action_for_sides(
                operation,
                carrier.operand,
                carrier.filled_side_is_left,
                false,
            )),
            RegionPointLocation::Boundary => {
                self.shared_fragment_action(carrier_index, fragment, overlaps, operation)
            }
        }
    }

    /// Find the overlap covering this whole fragment and let its first operand own any published boundary.
    pub(super) fn shared_fragment_action(
        &self,
        carrier_index: usize,
        fragment: &BezierSplitFragment2,
        overlaps: &[CarrierOverlap],
        operation: BooleanOp,
    ) -> ExactCurveResult<RegionFragmentAction> {
        let fragment_range = fragment.curve_region_parameter_range();
        let mut matching_overlap = None;
        for overlap in overlaps {
            let range = if overlap.first_carrier_index == carrier_index {
                Some(&overlap.first_range)
            } else if overlap.second_carrier_index == carrier_index {
                Some(&overlap.second_range)
            } else {
                None
            };
            if let Some(range) = range
                && self.data.carriers[carrier_index].range_contains_fragment(
                    range,
                    &fragment_range,
                    &self.data.policy,
                )?
            {
                matching_overlap = Some(overlap);
                break;
            }
        }
        let Some(overlap) = matching_overlap else {
            return Err(self.blocked(carrier_index, UncertaintyReason::Boundary));
        };
        if carrier_index >= self.data.first_carrier_count {
            return Ok(RegionFragmentAction::Discard);
        }
        let first = &self.data.carriers[overlap.first_carrier_index];
        let second = &self.data.carriers[overlap.second_carrier_index];
        let same_source_direction = overlap.orientation == CurveOverlapOrientation2::Same;
        let same_traversal = same_source_direction == (first.reversed == second.reversed);
        if let Some(action) =
            self.shared_algebraic_chord_action(overlap, fragment, same_traversal, operation)?
        {
            return Ok(action);
        }
        let second_left_in_first_direction = if same_traversal {
            second.filled_side_is_left
        } else {
            !second.filled_side_is_left
        };
        let left = operation.apply(first.filled_side_is_left, second_left_in_first_direction);
        let right = operation.apply(!first.filled_side_is_left, !second_left_in_first_direction);
        Ok(action_from_result_sides(left, right))
    }

    /// Decides coincident retained chords from the actual global occupancy on
    /// both sides of their shared image. Loop-local `filled_side_is_left`
    /// remains valid for a simple regularized boundary, but it cannot decide
    /// a span made internal by another loop of the same operand. The boundary
    /// side-ray kernel skips each owning source fragment at the common point,
    /// so no finite epsilon or inexact displacement is introduced.
    ///
    /// A geometric decline on the first chord permits a witness on the
    /// corresponding second range. Resource refusal stops the operation.
    /// Return `None` for an inapplicable support or point representation
    /// so the caller can apply the overlap's oriented fill sides.
    pub(super) fn shared_algebraic_chord_action(
        &self,
        overlap: &CarrierOverlap,
        first_fragment: &BezierSplitFragment2,
        same_traversal: bool,
        operation: BooleanOp,
    ) -> ExactCurveResult<Option<RegionFragmentAction>> {
        let BezierSplitFragment2::AlgebraicChord(first_chord) = first_fragment else {
            return Ok(None);
        };
        if !matches!(
            self.data.carriers[overlap.second_carrier_index].geometry,
            CurveSupport2::Line(_)
        ) {
            return Ok(None);
        }
        let representative = first_chord
            .representative_point(&self.data.policy)
            .map_err(|cause| self.invalid(overlap.first_carrier_index, cause))?;
        #[cfg(test)]
        let representative = certified_successor_tests::INJECTED_LOCATION_FAILURE
            .take()
            .map_or(representative, Classification::Uncertain);
        let representative = match representative {
            Classification::Decided(representative) => representative,
            Classification::Uncertain(first_reason) => {
                self.retryable_witness_reason(overlap.first_carrier_index, first_reason)?;
                let CurveSupport2::Line(second_chord) =
                    &self.data.carriers[overlap.second_carrier_index].geometry
                else {
                    unreachable!("shared algebraic chord action validated its second carrier")
                };
                let (Some(second_start), Some(second_end)) = (
                    overlap.second_range.start().as_algebraic_chord(),
                    overlap.second_range.end().as_algebraic_chord(),
                ) else {
                    return Err(self.blocked(overlap.first_carrier_index, first_reason));
                };
                let second_fragment =
                    crate::BezierAlgebraicChord2::from_certified_ordered_parameter_range(
                        second_chord,
                        second_start,
                        second_end,
                        &self.data.policy,
                    )
                    .map_err(|cause| self.invalid(overlap.second_carrier_index, cause))?;
                match second_fragment
                    .representative_point(&self.data.policy)
                    .map_err(|cause| self.invalid(overlap.second_carrier_index, cause))?
                {
                    Classification::Decided(representative) => representative,
                    Classification::Uncertain(reason) => {
                        return Err(self.blocked(overlap.second_carrier_index, reason));
                    }
                }
            }
        };
        let location_is_inside = |carrier_index: usize,
                                  classification: (Vec<i32>, RegionPointLocation)|
         -> ExactCurveResult<bool> {
            match classification.1 {
                RegionPointLocation::Inside => Ok(true),
                RegionPointLocation::Outside => Ok(false),
                RegionPointLocation::Boundary => {
                    Err(self.blocked(carrier_index, UncertaintyReason::Boundary))
                }
            }
        };
        let certified_regularized_sides =
            |carrier_index: usize, source_follows_reference_tangent: bool| {
                let region = self.region_for_carrier(carrier_index);
                if !region.has_regularized_filled_left_topology(&self.data.policy) {
                    return None;
                }
                let source_left_is_inside = self.data.carriers[carrier_index].filled_side_is_left;
                let reference_left_is_inside = if source_follows_reference_tangent {
                    source_left_is_inside
                } else {
                    !source_left_is_inside
                };
                Some([reference_left_is_inside, !reference_left_is_inside])
            };
        let (first_sides, second_sides) = match representative {
            CurvePoint2(CurvePointData2::Exact(point)) => {
                let (tangent_x, tangent_y) = first_chord
                    .support_line(&self.data.policy)
                    .map_err(|cause| self.invalid(overlap.first_carrier_index, cause))?
                    .map(|line| line.delta())
                    .or_else(|| first_chord.certified_unit_tangent())
                    .ok_or_else(|| {
                        self.blocked(overlap.first_carrier_index, UncertaintyReason::Unsupported)
                    })?;
                let classify = |carrier_index,
                                source_follows_reference_tangent|
                 -> ExactCurveResult<[bool; 2]> {
                    if let Some(sides) =
                        certified_regularized_sides(carrier_index, source_follows_reference_tangent)
                    {
                        return Ok(sides);
                    }
                    let classify_side = |left| {
                        self.fragment_side_classification_with_reference_tangent(
                            carrier_index,
                            &point,
                            None,
                            &tangent_x,
                            &tangent_y,
                            left,
                            source_follows_reference_tangent,
                        )
                        .and_then(|classification| {
                            location_is_inside(carrier_index, classification)
                        })
                    };
                    Ok([classify_side(true)?, classify_side(false)?])
                };
                (
                    classify(overlap.first_carrier_index, true)?,
                    classify(overlap.second_carrier_index, same_traversal)?,
                )
            }
            CurvePoint2(CurvePointData2::Algebraic(point)) => {
                let tangent = |axis| {
                    first_chord
                        .tangent_axis_sign(axis, &self.data.policy)
                        .map_err(|cause| self.invalid(overlap.first_carrier_index, cause))
                };
                let [tangent_x, tangent_y] = [tangent(Axis2::X)?, tangent(Axis2::Y)?];
                let classify = |carrier_index,
                                source_follows_reference_tangent|
                 -> ExactCurveResult<[bool; 2]> {
                    if let Some(sides) =
                        certified_regularized_sides(carrier_index, source_follows_reference_tangent)
                    {
                        return Ok(sides);
                    }
                    let classify_side = |left| {
                        self.algebraic_fragment_side_classification(
                            carrier_index,
                            &point,
                            tangent_x,
                            tangent_y,
                            left,
                        )
                        .and_then(|classification| {
                            location_is_inside(carrier_index, classification)
                        })
                    };
                    let source_sides = [classify_side(true)?, classify_side(false)?];
                    Ok(if source_follows_reference_tangent {
                        source_sides
                    } else {
                        [source_sides[1], source_sides[0]]
                    })
                };
                (
                    classify(overlap.first_carrier_index, true)?,
                    classify(overlap.second_carrier_index, same_traversal)?,
                )
            }
            CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
            | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
            | CurvePoint2(CurvePointData2::AnalyticParallel(_))
            | CurvePoint2(
                CurvePointData2::Similarity(_)
                | CurvePointData2::Endpoint(_)
                | CurvePointData2::Polynomial(_)
                | CurvePointData2::RationalImage(_),
            ) => {
                return Ok(None);
            }
        };
        Ok(Some(action_from_result_sides(
            operation.apply(first_sides[0], second_sides[0]),
            operation.apply(first_sides[1], second_sides[1]),
        )))
    }
}

/// Distinguish disjoint operands with the same point. Each strict operand
/// should prepare its own evidence once across repeated witnesses. Budgeted
/// calls and the approximate context must also work with no preparation.
#[test]
fn native_fragment_queries_are_local_to_operand_and_policy() {
    use super::certified_successor_tests::square_region;
    use crate::Point2;
    use CurveRegionBooleanOperand2::{First, Second};
    use RegionPointLocation::{Inside, Outside};
    use hypersolve::work_budget::{WorkBudget, with_budget};

    let left = square_region(0, 0, 4, 4);
    let right = square_region(6, 0, 10, 4);
    for policy in [
        CurveContext::STRICT,
        CurveContext::APPROXIMATE_512,
        CurveContext::STRICT,
    ] {
        let context = CurveRegionBooleanContext::try_new(&left, &right, &policy).unwrap();
        let check = || {
            for (point, first, second) in
                [(pt!(2, 1), Inside, Outside), (pt!(8, 1), Outside, Inside)]
            {
                for (owner, operand, expected) in [
                    (context.data.first_carrier_count, First, first),
                    (0, Second, second),
                ] {
                    assert_eq!(
                        context
                            .classify_point_evidence_off_boundary(
                                owner,
                                point.clone().into(),
                                operand
                            )
                            .unwrap(),
                        Classification::Decided(expected)
                    );
                }
            }
        };
        let prepared = || {
            context
                .data
                .operand_bounds
                .iter()
                .filter(|slot| {
                    slot.get()
                        .is_some_and(|bounds| bounds.native_query.get().is_some())
                })
                .count()
        };
        with_budget(WorkBudget::UNLIMITED, check).result.unwrap();
        assert_eq!(prepared(), 0);
        #[cfg(feature = "dispatch-trace")]
        {
            hyperreal::dispatch_trace::reset();
            hyperreal::dispatch_trace::with_recording(|| {
                check();
                check();
            });
            assert_eq!(
                hyperreal::dispatch_trace::take_trace().path_count(
                    "hypercurve",
                    "boolean-native-query",
                    "prepare"
                ),
                if policy == CurveContext::STRICT { 2 } else { 0 }
            );
        }
        check();
        assert_eq!(
            prepared(),
            if policy == CurveContext::STRICT { 2 } else { 0 }
        );
        with_budget(WorkBudget::UNLIMITED, check).result.unwrap();
    }
}

/// A denied preparation must leave the operand cell available for
/// a second exact attempt at the same interior witness.
#[test]
fn native_fragment_filter_refusal_is_retryable() {
    use super::certified_successor_tests::square_region;
    use crate::Point2;
    let left = square_region(0, 0, 4, 4);
    let right = square_region(6, 0, 10, 4);
    let context = CurveRegionBooleanContext::try_new(&left, &right, &CurveContext::STRICT).unwrap();
    let query = || {
        context
            .classify_point_evidence_off_boundary(
                context.data.first_carrier_count,
                pt!(2, 1).into(),
                CurveRegionBooleanOperand2::First,
            )
            .unwrap()
    };
    let retained = || {
        context.data.operand_bounds[0]
            .get()
            .is_some_and(|bounds| bounds.native_query.get().is_some())
    };
    assert_eq!(
        crate::bbox::tests::refuse_bound_point(0, query),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert!(!retained());
    assert_eq!(
        query(),
        Classification::Decided(RegionPointLocation::Inside)
    );
    assert!(retained());
    assert_eq!(
        query(),
        Classification::Decided(RegionPointLocation::Inside)
    );
}

/// A failed first allocation on either path must leave the shared
/// operand slot empty. A retry can prepare it and prove separation.
#[test]
fn operand_cache_allocation_retries_both_paths() {
    use super::certified_successor_tests::square_region;
    use crate::Point2;
    let first = square_region(0, 0, 4, 4);
    let second = square_region(6, 0, 10, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new(&first, &second, &policy).unwrap();
        let separate = || context.carrier_bounds_are_outside_other_region(0);
        assert_eq!(
            storage::refuse_box_for::<RegionOperandBounds<'_>, _>(separate),
            Err(context.blocked(0, UncertaintyReason::StorageUnavailable))
        );
        assert!(context.data.operand_bounds[1].get().is_none());
        let denied = || {
            assert_eq!(
                separate(),
                Err(context.blocked(0, UncertaintyReason::BudgetExhausted))
            );
        };
        crate::test_support::after_denial(denied);
        assert!(context.data.operand_bounds[1].get().is_none());
        assert_eq!(separate(), Ok(true));
        crate::test_support::after_denial(denied);
        assert_eq!(separate(), Ok(true));
        assert!(
            context.data.operand_bounds[1].get().unwrap().refinements[0]
                .get()
                .is_some()
        );
        assert!(context.data.operand_bounds[0].get().is_none());
        if policy == CurveContext::STRICT {
            let locate = || {
                context.classify_point_evidence_off_boundary(
                    context.data.first_carrier_count,
                    pt!(2, 1).into(),
                    CurveRegionBooleanOperand2::First,
                )
            };
            assert_eq!(
                storage::refuse_box_for::<RegionOperandBounds<'_>, _>(locate),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            );
            assert!(context.data.operand_bounds[0].get().is_none());
            assert_eq!(
                locate(),
                Ok(Classification::Decided(RegionPointLocation::Inside))
            );
            assert!(
                context.data.operand_bounds[0]
                    .get()
                    .unwrap()
                    .native_query
                    .get()
                    .is_some()
            );
        }
    }
}

/// Probe from (−1,−1) to (2,1) through the bottom edge at (1/2,0).
/// A denied crossing row must end both direction and policy search.
#[test]
fn retained_crossings_require_storage() {
    use super::certified_successor_tests::square_region;
    use crate::Point2;
    use RetainedPointProbeClassification::{FilledRegion, LoopParity};
    let square = square_region(0, 0, 4, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&square, &policy).unwrap();
        for kind in [FilledRegion, LoopParity] {
            let query = || {
                context.classify_retained_point_off_boundary_by_probe(
                    0,
                    pt!(2, 1).into(),
                    CurveRegionBooleanOperand2::First,
                    kind,
                )
            };
            let expected = Ok(Classification::Decided(RegionPointLocation::Inside));
            assert_eq!(query(), expected);
            assert_eq!(
                storage::refuse_workspace_for::<(&CurveParameter2, bool, usize), _>(1, query),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            );
            let token = crate::CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let stopped = storage::interrupt_workspace_for::<
                        (&CurveParameter2, bool, usize),
                        _,
                    >(1, 0, Some(token.clone()), query);
                    assert_eq!(
                        stopped,
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    );
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace as trace;
                let operation = match kind {
                    FilledRegion => "retained-point-probe",
                    LoopParity => "retained-loop-parity-probe",
                };
                trace::reset();
                assert_eq!(trace::with_recording(query), expected);
                assert_eq!(
                    trace::take_trace().path_count("hypercurve", operation, "inside"),
                    1
                );
            }
            #[cfg(not(feature = "dispatch-trace"))]
            assert_eq!(query(), expected);
        }
        // Nesting consumes the same parity result through the loop adapter.
        let nesting = || {
            classify_retained_point_evidence_against_loop_by_probe(
                &square,
                0,
                pt!(2, 1).into(),
                &policy,
            )
        };
        assert_eq!(
            storage::refuse_workspace_for::<(&CurveParameter2, bool, usize), _>(1, nesting),
            Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert_eq!(
            nesting(),
            Ok(Classification::Decided(ContourPointLocation::Inside))
        );
    }
}

/// A boundary with no carriers has no owner for an error. Report
/// exhausted work through the classification before deciding outside.
#[test]
fn empty_probe_stops_on_denial() {
    let empty = CurveRegion2::empty();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context =
            CurveRegionBooleanContext::try_new_curve_boundary(&[], &empty, &policy).unwrap();
        let query = || {
            context.classify_retained_point_off_boundary_by_probe(
                0,
                crate::Point2::new(Real::zero(), Real::zero()).into(),
                CurveRegionBooleanOperand2::Second,
                RetainedPointProbeClassification::FilledRegion,
            )
        };
        crate::test_support::after_denial(|| {
            assert_eq!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
        assert_eq!(
            query(),
            Ok(Classification::Decided(RegionPointLocation::Outside))
        );
    }
}

/// Two copies of the same directed edge have a usable second witness.
/// Only geometric uncertainty permits the second copy to decide the side.
#[test]
fn shared_chord_witness_requires_resources() {
    use super::certified_successor_tests::{INJECTED_LOCATION_FAILURE, square_region};
    let square = square_region(0, 0, 4, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new(&square, &square, &policy).unwrap();
        let split = context.build_split_topology().unwrap();
        let query = |index: usize, operation| {
            context.shared_fragment_action(
                index,
                &split.split_fragments[index][0].fragment,
                &split.overlaps,
                operation,
            )
        };
        for (operation, expected) in [
            (BooleanOp::Union, RegionFragmentAction::Keep),
            (BooleanOp::Intersection, RegionFragmentAction::Keep),
            (BooleanOp::Difference, RegionFragmentAction::Discard),
            (BooleanOp::Xor, RegionFragmentAction::Discard),
        ] {
            for reason in [
                UncertaintyReason::StorageUnavailable,
                UncertaintyReason::BudgetExhausted,
            ] {
                INJECTED_LOCATION_FAILURE.set(Some(reason));
                let refused = query(0, operation);
                assert_eq!(INJECTED_LOCATION_FAILURE.take(), None);
                assert_eq!(refused, Err(context.blocked(0, reason)));
            }
            INJECTED_LOCATION_FAILURE.set(Some(UncertaintyReason::Unsupported));
            assert_eq!(query(0, operation), Ok(expected));
            assert_eq!(INJECTED_LOCATION_FAILURE.take(), None);
            assert_eq!(query(0, operation), Ok(expected));
            assert_eq!(
                query(context.data.first_carrier_count, operation),
                Ok(RegionFragmentAction::Discard)
            );
        }
    }
}
