//! Ownership and evidence transfer for selected semicircle intervals.
//! Cuts and tangent claims use ascending chart order. Reversal changes
//! traversal, while a new support invalidates both endpoint image slots.

use super::*;

impl BezierAlgebraicCuspSemicircleFragment2 {
    /// Check that the caller may use the construction policy retained with this range.
    /// An incompatible context returns the typed policy error.
    pub(crate) fn validate_policy(&self, policy: &CurveContext) -> CurveResult<()> {
        policy.validate_retained_policy(self.data.policy)
    }

    /// Consume the range qualification, including its frame and selected endpoint
    /// policies, before using a cached image or an endpoint identity.
    pub(crate) fn consume_policy(&self, policy: &CurveContext) -> Classification<()> {
        policy.consume_retained_policy(self.data.policy)
    }

    /// Publish the completed range only while work is permitted.
    /// A refused owner drops the new record and leaves any input
    /// fragments and their independent endpoint caches intact.
    fn share(data: BezierAlgebraicCuspSemicircleFragmentData2) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            crate::storage::share(data).map(|data| Self { data })
        })
    }

    /// Select the forward unit chart without tangent claims. Replay
    /// the frame policy and propagate a refused fragment owner.
    pub(crate) fn full(
        semicircle: BezierAlgebraicCuspSemicircle2,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        Self::from_certified_range(
            semicircle,
            BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()),
            BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()),
            false,
            policy,
        )
    }

    /// Prove `0 <= start < end <= 1` before selecting the range. Reversal changes
    /// traversal through those ordered cuts. A proved violation is an invalid range,
    /// and an unresolved comparison returns its uncertainty. Complementary cuts can
    /// share the proof against one half and the lower unit bound.
    /// A resource failure during ordering or publication stops the proof.
    pub(crate) fn try_new(
        semicircle: BezierAlgebraicCuspSemicircle2,
        start: BezierAlgebraicCuspSemicircleParameter2,
        end: BezierAlgebraicCuspSemicircleParameter2,
        reversed: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let parallel_complement = start.parallel_complementary_to(&end, policy)?;
        if let Some(Classification::Uncertain(reason)) = parallel_complement
            && reason.is_resource_failure()
        {
            return Ok(Classification::Uncertain(reason));
        }
        let parameter_order = if matches!(parallel_complement, Some(Classification::Decided(true)))
        {
            // For end=1-start, start<end is exactly start<1/2. Retain the
            // complement result for the unit-range proof below instead of
            // reconstructing its two-radical certificate twice.
            start.order_to_real(&(Real::one() / Real::from(2_i8))?, policy)?
        } else {
            start.cmp_by_refinement(&end, policy)?
        };
        match parameter_order {
            Classification::Decided(std::cmp::Ordering::Less) => {}
            Classification::Decided(std::cmp::Ordering::Equal | std::cmp::Ordering::Greater) => {
                return Err(CurveError::InvalidBezierRange);
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let start_order = match start.order_to_real(&Real::zero(), policy)? {
            Classification::Decided(std::cmp::Ordering::Less) => {
                return Err(CurveError::InvalidBezierRange);
            }
            Classification::Decided(order) => order,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let end_order = if matches!(parallel_complement, Some(Classification::Decided(true))) {
            // If end=1-start, comparing end with 1 is exactly the reverse of
            // comparing start with 0. Reuse the strict pair certificate rather
            // than replaying a differently gauged analytic carrier to the
            // terminal refinement bound.
            start_order.reverse()
        } else {
            decided!(end.order_to_real(&Real::one(), policy)?, Ok)
        };
        if end_order == std::cmp::Ordering::Greater {
            return Err(CurveError::InvalidBezierRange);
        }
        crate::policy::classify_resource_errors(
            Self::from_certified_range(semicircle, start, end, reversed, policy)
                .map(Classification::Decided),
        )
    }

    /// Restrict to two cuts already proved in ascending order on this
    /// chart. Replay the original range and both selected maps before
    /// sharing a whole fragment or inheriting its surviving tangencies.
    /// A policy mismatch, withdrawn permission or work refusal leaves
    /// the original fragment unchanged and returns the blocker.
    pub(crate) fn restrict_certified(
        &self,
        start: &BezierAlgebraicCuspSemicircleParameter2,
        end: &BezierAlgebraicCuspSemicircleParameter2,
        reversed: bool,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        require_projection(policy.admit_retained_policy(self.data.policy)?)?;
        require_projection(start.consume_policy(policy)?)?;
        require_projection(end.consume_policy(policy)?)?;
        if start.shares_exact_evidence(self.start_parameter())
            && end.shares_exact_evidence(self.end_parameter())
        {
            return if reversed == self.is_reversed() {
                Ok(self.clone())
            } else {
                self.reversed()
            };
        }
        Self::from_certified_range(
            self.semicircle().clone(),
            start.clone(),
            end.clone(),
            reversed,
            policy,
        )?
        .inherit_certified_tangent_endpoints(self)
    }

    /// Builds a range already certified by the authoritative construction
    /// that produced its mapped endpoint.
    ///
    /// Retained fillets derive the endpoint from a common exact offset center
    /// and separately certify the directed tangent sweep to be within this
    /// half circle. Replaying the mapped parameter's radical order here would
    /// duplicate that proof and may lose it through expression rearrangement.
    /// Check admission of the frame and cuts before storing the interval.
    /// A policy mismatch, blocked dependency or storage failure propagates.
    pub(crate) fn from_certified_range(
        semicircle: BezierAlgebraicCuspSemicircle2,
        start: BezierAlgebraicCuspSemicircleParameter2,
        end: BezierAlgebraicCuspSemicircleParameter2,
        reversed: bool,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        require_projection(semicircle.consume_frame_policy(policy)?)?;
        require_projection(start.consume_policy(policy)?)?;
        require_projection(end.consume_policy(policy)?)?;
        let policy = policy.retained_object_policy_with_dependencies(
            semicircle
                .data
                .frame
                .evidence_policy()
                .into_iter()
                .chain(start.evidence_policy())
                .chain(end.evidence_policy()),
        );
        Self::share(BezierAlgebraicCuspSemicircleFragmentData2 {
            semicircle,
            start,
            end,
            start_point_image: OnceLock::new(),
            end_point_image: OnceLock::new(),
            certified_tangent_endpoints: 0,
            reversed,
            policy,
        })
    }

    /// Replace the two source-indexed tangent claims. Reuse an unchanged
    /// record or edit a unique one in place. Refusing a private copy for
    /// a changed shared record cannot modify its other readers.
    fn with_tangent_bits(mut self, bits: u8) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            if self.data.certified_tangent_endpoints != bits {
                if let Some(data) = triomphe::Arc::get_mut(&mut self.data) {
                    data.certified_tangent_endpoints = bits;
                } else {
                    self.data =
                        crate::storage::share(BezierAlgebraicCuspSemicircleFragmentData2 {
                            certified_tangent_endpoints: bits,
                            ..(*self.data).clone()
                        })?;
                }
            }
            Ok(self)
        })
    }

    /// Marks both traversal endpoints as tangential to their authored
    /// boundary neighbors.
    ///
    /// Fillet and round-join construction proves this topology before either
    /// endpoint is split into independent selected fields.  Retaining two
    /// bits lets later unary regularization consume that proof directly
    /// instead of reconstructing a circle/line resultant.
    /// A refused copy or cancellation blocks publication.
    pub(crate) fn with_certified_tangent_endpoints(self) -> CurveResult<Self> {
        self.with_tangent_bits(0b11)
    }

    /// Clear both authored-neighbor tangent claims on this copy. The geometric
    /// range and its selected endpoints remain available to independent predicates.
    /// If detaching fails the caller must discard the new traversal.
    pub(crate) fn without_certified_tangent_endpoints(self) -> CurveResult<Self> {
        self.with_tangent_bits(0)
    }

    /// Read the authored tangency bit for the requested traversal end, accounting
    /// for reversal. An unset bit leaves tangency to a geometric predicate.
    pub(crate) fn certified_tangent_endpoint(&self, start_endpoint: bool) -> bool {
        let source_start = start_endpoint != self.data.reversed;
        self.data.certified_tangent_endpoints & if source_start { 1 } else { 2 } != 0
    }

    /// Recognize a traversal endpoint constructed by the selected chord-normal
    /// contact map. This inspects the retained construction variant.
    pub(crate) fn selected_chord_normal_contact_endpoint(&self, start_endpoint: bool) -> bool {
        matches!(
            self.endpoint_parameter(start_endpoint),
            BezierAlgebraicCuspSemicircleParameter2::Mapped(parameter)
                if matches!(
                    parameter.as_ref(),
                    BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedChordNormalContact { .. }
                )
        )
    }

    /// Preserves only the authored outer-endpoint certificates retained by a
    /// selected-circle subrange.  Interior arrangement cuts deliberately gain
    /// no tangent claim.
    /// The caller certifies a common source chart. Report a refused copy.
    pub(crate) fn inherit_certified_tangent_endpoints(self, source: &Self) -> CurveResult<Self> {
        let inherited = |parameter: &BezierAlgebraicCuspSemicircleParameter2| {
            u8::from(
                source.data.certified_tangent_endpoints & 1 != 0
                    && parameter.shares_exact_evidence(&source.data.start),
            ) | (u8::from(
                source.data.certified_tangent_endpoints & 2 != 0
                    && parameter.shares_exact_evidence(&source.data.end),
            ) << 1)
        };
        let bits = (inherited(&self.data.start) != 0) as u8
            | (((inherited(&self.data.end) != 0) as u8) << 1);
        self.with_tangent_bits(bits)
    }

    /// Borrow the untrimmed supporting half-circle shared by the two chart cuts.
    pub(crate) fn semicircle(&self) -> &BezierAlgebraicCuspSemicircle2 {
        &self.data.semicircle
    }

    /// Borrow the lower cut in the ascending source chart, including on a reversed fragment.
    pub(crate) fn start_parameter(&self) -> &BezierAlgebraicCuspSemicircleParameter2 {
        &self.data.start
    }

    /// Borrow the upper cut in the ascending source chart, including on a reversed fragment.
    pub(crate) fn end_parameter(&self) -> &BezierAlgebraicCuspSemicircleParameter2 {
        &self.data.end
    }

    /// Whether traversal proceeds from the upper source cut toward the lower cut.
    pub(crate) fn is_reversed(&self) -> bool {
        self.data.reversed
    }

    /// Reverse traversal over the same two cuts. Carry source-indexed endpoint images,
    /// tangent bits and the range qualification into the reversed fragment.
    /// A refused copy leaves the ascending cuts and caches usable.
    pub(crate) fn reversed(&self) -> CurveResult<Self> {
        Self::share(BezierAlgebraicCuspSemicircleFragmentData2 {
            reversed: !self.data.reversed,
            ..(*self.data).clone()
        })
    }

    /// Transport this test fragment using a fresh cache for the supplied similarity.
    #[cfg(test)]
    pub(crate) fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        self.transform_similarity_cached(
            transform,
            &mut BezierAlgebraicCuspSemicircleSimilarityCache2::default(),
        )
    }

    /// Transport the supporting half-circle and both selected cuts through one
    /// similarity. The caller shares the cache only within that transform. Preserve
    /// traversal and tangent incidence and recompute endpoint images in the new frame.
    /// A failed transform or refused owner leaves the source in its original frame.
    pub(crate) fn transform_similarity_cached<'a>(
        &self,
        transform: &'a Similarity2,
        cache: &mut BezierAlgebraicCuspSemicircleSimilarityCache2<'a>,
    ) -> CurveResult<Self> {
        let semicircle = cache.semicircle(&self.data.semicircle, transform)?;
        let start = cache.parameter(&self.data.start, &self.data.semicircle, transform)?;
        let end = cache.parameter(&self.data.end, &self.data.semicircle, transform)?;
        Self::share(BezierAlgebraicCuspSemicircleFragmentData2 {
            semicircle,
            start,
            end,
            start_point_image: OnceLock::new(),
            end_point_image: OnceLock::new(),
            certified_tangent_endpoints: self.data.certified_tangent_endpoints,
            reversed: self.data.reversed,
            policy: self.data.policy,
        })
    }

    /// Composes a left offset while retaining this fragment's exact circle
    /// parameter interval.
    ///
    /// Reversed fragments traverse the supporting semicircle in the opposite
    /// direction, so their left parallel is the carrier's right parallel.
    /// Endpoint images are deliberately rebuilt from the new radius rather
    /// than copied from the source circle. Preserve the range receipt
    /// and any newly consumed qualification. Only a proved collapse
    /// returns a decided absence. Storage or work refusal stops the edit.
    pub(crate) fn offset_left(
        &self,
        distance: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        decided!(policy.admit_retained_policy(self.data.policy)?, Ok);
        let carrier_distance = if self.data.reversed {
            -distance
        } else {
            distance.clone()
        };
        let semicircle = match self
            .data
            .semicircle
            .offset_left(&carrier_distance, policy)?
        {
            Classification::Decided(Some(semicircle)) => semicircle,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        crate::policy::classify_resource_errors(
            Self::share(BezierAlgebraicCuspSemicircleFragmentData2 {
                semicircle,
                start: self.data.start.clone(),
                end: self.data.end.clone(),
                start_point_image: OnceLock::new(),
                end_point_image: OnceLock::new(),
                certified_tangent_endpoints: self.data.certified_tangent_endpoints,
                reversed: self.data.reversed,
                policy: policy.retained_object_policy_with_dependencies([self.data.policy]),
            })
            .map(|fragment| Classification::Decided(Some(fragment))),
        )
    }

    /// Coalesces two traversal-contiguous fragments of one selected circle.
    ///
    /// Shared retained evidence is the constant-time path. An independently
    /// reconstructed but exactly equal cut may use the existing parameter
    /// comparator. A geometric decline leaves the separate pieces in use.
    /// A refusal blocks the operation. Keep both input qualifications and
    /// any terminal comparison along with the two surviving outer witnesses.
    pub(crate) fn coalesced_with_next(
        &self,
        next: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Option<Self>> {
        self.validate_policy(policy)?;
        next.validate_policy(policy)?;
        crate::policy::check_curve_work()?;
        if self.data.semicircle != next.data.semicircle || self.data.reversed != next.data.reversed
        {
            return Ok(None);
        }
        require_projection(self.consume_policy(policy))?;
        require_projection(next.consume_policy(policy))?;
        let current_end = self.endpoint_parameter(false);
        let next_start = next.endpoint_parameter(true);
        if !current_end.shares_exact_evidence(next_start)
            && crate::policy::optional_projection(
                current_end.cmp_by_refinement(next_start, policy)?,
            )? != Some(std::cmp::Ordering::Equal)
        {
            return Ok(None);
        }
        let (start, start_point_image, end, end_point_image) = if self.data.reversed {
            (
                next.data.start.clone(),
                cloned_once_lock(&next.data.start_point_image),
                self.data.end.clone(),
                cloned_once_lock(&self.data.end_point_image),
            )
        } else {
            (
                self.data.start.clone(),
                cloned_once_lock(&self.data.start_point_image),
                next.data.end.clone(),
                cloned_once_lock(&next.data.end_point_image),
            )
        };
        let certified_tangent_endpoints = if self.data.reversed {
            (next.data.certified_tangent_endpoints & 1)
                | (self.data.certified_tangent_endpoints & 2)
        } else {
            (self.data.certified_tangent_endpoints & 1)
                | (next.data.certified_tangent_endpoints & 2)
        };
        Self::share(BezierAlgebraicCuspSemicircleFragmentData2 {
            semicircle: self.data.semicircle.clone(),
            start,
            end,
            start_point_image,
            end_point_image,
            certified_tangent_endpoints,
            reversed: self.data.reversed,
            policy: policy
                .retained_object_policy_with_dependencies([self.data.policy, next.data.policy]),
        })
        .map(Some)
    }
}
