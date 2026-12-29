//! Parallel-pair intersection sets, contacts, components and overlaps.

use super::*;

/// One exactly replayed contact between two analytic Bezier parallels.
///
/// The parameter pair is the lossless point construction: evaluating the two
/// supplied carriers at these parameters denotes the same exact affine point.
/// Keeping only the pair avoids embedding either clone-shared carrier—or a
/// second algebraic point expression—in every topology event.
/// Selected component boundaries retain their local field and source map;
/// they do not require reconstruction as standalone polynomial roots.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierParallelPairIntersectionContact2 {
    /// Source parameter on the first parallel, retaining the selected chart when present.
    pub(in crate::bezier_offset) first_parameter: CurveParameter2,
    /// Paired source parameter on the second parallel at the same affine point.
    pub(in crate::bezier_offset) second_parameter: CurveParameter2,
    /// Whether replay established transversality. A missing proof leaves this false.
    pub(in crate::bezier_offset) certified_transverse: bool,
    /// Sign of the ordered tangent determinant in the queried parameter directions, when decided.
    pub(in crate::bezier_offset) tangent_cross_sign: Option<RealSign>,
    /// Sign of the tangent inner product in those directions, when decided independently.
    pub(in crate::bezier_offset) tangent_dot_sign: Option<RealSign>,
}

impl BezierParallelPairIntersectionContact2 {
    /// Returns the exact parameter on the first analytic parallel.
    pub const fn first_parameter(&self) -> &CurveParameter2 {
        &self.first_parameter
    }

    /// Returns the exact parameter on the second analytic parallel.
    pub const fn second_parameter(&self) -> &CurveParameter2 {
        &self.second_parameter
    }

    /// Returns whether exact tangent directions on the queried branches certify a crossing.
    pub const fn is_certified_transverse(&self) -> bool {
        self.certified_transverse
    }

    /// Returns the certified sign of the first parallel tangent crossed with
    /// the second parallel tangent, when exact replay decided it.
    pub const fn tangent_cross_sign(&self) -> Option<RealSign> {
        self.tangent_cross_sign
    }

    /// Returns the certified sign of the first parallel tangent dotted with
    /// the second parallel tangent, when exact replay decided it.
    ///
    /// Together with [`Self::tangent_cross_sign`], this distinguishes equal
    /// and opposite tangent directions at a tangent contact without sampling
    /// either selected parameter.
    pub const fn tangent_dot_sign(&self) -> Option<RealSign> {
        self.tangent_dot_sign
    }
}

/// One exact positive-dimensional parameter component with zero-dimensional image.
///
/// A missing parameter means that the complete queried domain of that
/// operand belongs to this component. At least one parameter is missing.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierParallelPairIntersectionParameterComponent2 {
    /// First source coordinate fixed by incidence, or the entire queried first range.
    pub(in crate::bezier_offset) first_parameter: Option<BezierParameter2>,
    /// Second source coordinate fixed by incidence, or the entire queried second range.
    pub(in crate::bezier_offset) second_parameter: Option<BezierParameter2>,
    /// Common exact image of all parameter pairs in this component.
    pub(in crate::bezier_offset) point: crate::CurvePoint2,
}

impl BezierParallelPairIntersectionParameterComponent2 {
    /// Returns the fixed first parameter, or `None` for its complete domain.
    pub const fn first_parameter(&self) -> Option<&BezierParameter2> {
        self.first_parameter.as_ref()
    }

    /// Returns the fixed second parameter, or `None` for its complete domain.
    pub const fn second_parameter(&self) -> Option<&BezierParameter2> {
        self.second_parameter.as_ref()
    }

    /// Returns retained exact evidence for the component's single image point.
    pub const fn point(&self) -> &crate::CurvePoint2 {
        &self.point
    }
}

/// Selected contacts between two analytic parallels. The parameter pair
/// identifies the common image without copying either curve into the set.
pub(crate) type BezierParallelPairIntersectionSet2 = ParallelIntersectionSet2<
    BezierParallelPairIntersectionContact2,
    BezierParallelPairIntersectionParameterComponent2,
>;

/// Unpaired parameter projections survive copying and operand exchange
/// without reallocating either list. They do not certify any contact.
type ResidualProjection = CurveIntersectionCandidates2<triomphe::Arc<[BezierParameter2]>>;

/// A reason the retained contacts do not exhaust the query. Separate
/// projections must keep their own two axes to avoid spurious cross pairs.
#[derive(Clone, Debug, PartialEq)]
enum PendingReplay {
    /// Replay of this projected system has not finished.
    Projection(
        /// The original two parameter axes, without a pairing claim.
        ResidualProjection,
    ),
    /// Two retained visits could not be distinguished or identified.
    ContactEquality(
        /// The geometric obstruction to proving equality or separation.
        UncertaintyReason,
    ),
}

impl PendingReplay {
    /// A fresh query has at most one residual system. A merge can retain several.
    fn from_projection(projection: Option<ResidualProjection>) -> Classification<Vec<Self>> {
        match projection {
            Some(value) => crate::storage::singleton(Self::Projection(value)),
            None => Classification::Decided(Vec::new()),
        }
    }
}

/// Less frequent evidence for a parallel intersection. A proved component
/// remains usable when another branch still needs projection replay.
#[derive(Clone, Debug, PartialEq)]
struct ParallelIntersectionSupplement2<P> {
    /// Families with a single image point and at least one free parameter.
    parameter_components: Vec<P>,
    /// Selected branch certificates for positive-length overlaps.
    component_overlaps: Vec<BezierParameterComponentOverlap2>,
    /// Empty exactly when the known events exhaust the query.
    pending: Vec<PendingReplay>,
}

/// Intersection evidence in query order. A contact records two source
/// parameters and, for a rational partner, the common point. A point
/// family has its own type for each pairing. All lists are independent.
/// Check [completeness](Self::is_complete) before excluding other events.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ParallelIntersectionSet2<C, P> {
    /// Isolated selected-branch visits. An empty list needs no owner.
    contacts: Option<triomphe::Arc<[C]>>,
    /// Oriented parameter ranges of certified positive-length common images.
    overlaps: Option<triomphe::Arc<[RationalBezierIntersectionOverlap2]>>,
    /// One shared owner for families, overlap maps and unresolved projections.
    supplement: Option<triomphe::Arc<ParallelIntersectionSupplement2<P>>>,
}

/// Move a nonempty list into its final shared owner. An interrupted
/// operation cannot publish an empty answer or a partially filled slice.
pub(super) fn shared_events<T>(
    values: impl IntoIterator<Item = T, IntoIter: ExactSizeIterator>,
) -> Classification<Option<triomphe::Arc<[T]>>> {
    decided!(crate::policy::decided_after_work(()));
    let values = values.into_iter();
    if values.len() == 0 {
        return Classification::Decided(None);
    }
    crate::storage::share_slice(values).map(Some)
}

/// Exact incident-cell pair result, retaining every discovered correspondence
/// and point-image family beside the ordinary finite kernel evidence.
pub(crate) struct BezierParallelPairDomainIntersectionSet2 {
    /// Finite-kernel output, including any retained unpaired candidate evidence.
    pub(in crate::bezier_offset) intersections: BezierParallelPairIntersectionSet2,
    /// Selected parameter components from the incident-cell query in operand order.
    pub(in crate::bezier_offset) components: Vec<CurveParameterComponent2>,
}

impl BezierParallelPairDomainIntersectionSet2 {
    /// Carries the enumerated result when the query has no separately retained components.
    pub(super) fn enumerated(intersections: BezierParallelPairIntersectionSet2) -> Self {
        Self {
            intersections,
            components: Vec::new(),
        }
    }

    /// Returns the discovered components with an empty finite-event list. A caller seeking
    /// residual contacts must request their enumeration.
    pub(super) fn from_components(components: Vec<CurveParameterComponent2>) -> Self {
        Self {
            intersections: ParallelIntersectionSet2 {
                contacts: None,
                overlaps: None,
                supplement: None,
            },
            components,
        }
    }

    /// Keeps selected components alongside the result of finite replay.
    pub(super) fn with_components(
        intersections: BezierParallelPairIntersectionSet2,
        components: Vec<CurveParameterComponent2>,
    ) -> Self {
        Self {
            intersections,
            components,
        }
    }

    /// Transfers both parts to consumers that split or reconstruct the retained domains.
    pub(crate) fn into_parts(
        self,
    ) -> (
        BezierParallelPairIntersectionSet2,
        Vec<CurveParameterComponent2>,
    ) {
        (self.intersections, self.components)
    }
}

/// Classifies rational incidence on retained finite source domains. Both original weights
/// must be nonzero throughout their ranges. A constant image contributes an entire
/// parameter axis for each incidence on the other curve. For other pairs, zero-distance
/// replay uses the original equations with the requested diagonal selection. Consumers
/// must check completeness before treating the enumerated contacts as exhaustive.
pub(crate) fn rational_pair_intersections_on_ranges(
    first: &RationalBezier2,
    second: &RationalBezier2,
    ranges: [&CurveParameterRange2; 2],
    off_diagonal: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelPairIntersectionSet2>> {
    let strict = policy.strict_counterpart();
    for (source, range) in [first, second].into_iter().zip(ranges) {
        match polynomial_is_nonzero_on_parameter_range(
            &source.homogeneous_power_basis()?.weight,
            range,
            &strict,
        )? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    for (axis, source) in [first, second].into_iter().enumerate() {
        let Some(point) = decided!(
            crate::policy::optional_specialization(
                crate::BezierSubcurve2::Rational(source.clone()).point_image(&strict)
            ),
            Ok
        ) else {
            continue;
        };
        let other_axis = 1 - axis;
        let other = [first, second][other_axis];
        let incidence = decided!(
            other.point_incidence_on_range(&point, ranges[other_axis], &strict)?,
            Ok
        );
        let point = CurvePoint2::from(point);
        let components = match incidence {
            crate::RationalBezierPointIncidence2::EntireCurve => {
                decided!(
                    crate::storage::singleton(BezierParallelPairIntersectionParameterComponent2 {
                        first_parameter: None,
                        second_parameter: None,
                        point,
                    }),
                    Ok
                )
            }
            crate::RationalBezierPointIncidence2::Parameters(parameters) => {
                let mut components = decided!(crate::storage::workspace(parameters.len()), Ok);
                components.extend(parameters.into_iter().map(|parameter| {
                    let mut parameters = [None, None];
                    parameters[other_axis] = Some(parameter);
                    let [first_parameter, second_parameter] = parameters;
                    BezierParallelPairIntersectionParameterComponent2 {
                        first_parameter,
                        second_parameter,
                        point: point.clone(),
                    }
                }));
                components
            }
        };
        return Ok(BezierParallelPairIntersectionSet2::publish(
            [],
            [],
            components,
            Vec::new(),
            None,
        ));
    }
    let first = first.parallel_left(Real::zero())?;
    let second = second.parallel_left(Real::zero())?;
    Ok(first
        .zero_distance_pair_intersections_in_domain(
            &second,
            ranges.map(|range| CurveParameterDomain2::new(range, None)),
            false,
            off_diagonal,
            ParameterComponentQuery2::RetainFinite,
            None,
            &strict,
        )?
        .map(|result| {
            debug_assert!(result.components.is_empty());
            result.intersections
        }))
}

impl<C, P> ParallelIntersectionSet2<C, P> {
    /// Publish only the events proved by replay. A residual projection
    /// keeps the enumeration incomplete even when all lists are empty.
    /// Failure to allocate any owner discards the entire construction.
    pub(super) fn publish(
        contacts: impl IntoIterator<Item = C, IntoIter: ExactSizeIterator>,
        overlaps: impl IntoIterator<
            Item = RationalBezierIntersectionOverlap2,
            IntoIter: ExactSizeIterator,
        >,
        parameter_components: Vec<P>,
        component_overlaps: Vec<BezierParameterComponentOverlap2>,
        residual: Option<ResidualProjection>,
    ) -> Classification<Self> {
        let contacts = decided!(shared_events(contacts));
        let overlaps = decided!(shared_events(overlaps));
        Self::from_shared(
            contacts,
            overlaps,
            parameter_components,
            component_overlaps,
            decided!(PendingReplay::from_projection(residual)),
        )
    }

    /// Attach the less common evidence in one allocation. Keep existing
    /// immutable event lists shared when converting an unchanged chart.
    fn from_shared(
        contacts: Option<triomphe::Arc<[C]>>,
        overlaps: Option<triomphe::Arc<[RationalBezierIntersectionOverlap2]>>,
        parameter_components: Vec<P>,
        component_overlaps: Vec<BezierParameterComponentOverlap2>,
        pending: Vec<PendingReplay>,
    ) -> Classification<Self> {
        let supplement = if parameter_components.is_empty()
            && component_overlaps.is_empty()
            && pending.is_empty()
        {
            None
        } else {
            match crate::storage::share(ParallelIntersectionSupplement2 {
                parameter_components,
                component_overlaps,
                pending,
            }) {
                Ok(owner) => Some(owner),
                Err(error) => return crate::policy::projection_failure(error),
            }
        };
        crate::policy::decided_after_work(Self {
            contacts,
            overlaps,
            supplement,
        })
    }

    /// Publish replayed visits against the exact ranges already owned by
    /// discovery. Move the maps intact even if a residual remains undecided.
    pub(super) fn replayed(
        contacts: Vec<C>,
        overlaps: Option<triomphe::Arc<[RationalBezierIntersectionOverlap2]>>,
        maps: Vec<BezierParameterComponentOverlap2>,
        residual: Option<ResidualProjection>,
    ) -> Classification<Self> {
        Self::from_shared(
            decided!(shared_events(contacts)),
            overlaps,
            Vec::new(),
            maps,
            decided!(PendingReplay::from_projection(residual)),
        )
    }

    /// Complete finite replay with no point families or additional chart maps.
    pub(super) fn complete(
        contacts: impl IntoIterator<Item = C, IntoIter: ExactSizeIterator>,
        overlaps: impl IntoIterator<
            Item = RationalBezierIntersectionOverlap2,
            IntoIter: ExactSizeIterator,
        >,
    ) -> Classification<Self> {
        Self::publish(contacts, overlaps, Vec::new(), Vec::new(), None)
    }

    /// A completed query with no isolated visits, overlaps or point families.
    #[cfg(test)]
    pub(crate) fn is_empty(&self) -> bool {
        self.is_complete()
            && self.contacts().is_empty()
            && self.overlaps().is_empty()
            && self.parameter_components().is_empty()
            && self.component_overlaps().is_empty()
    }

    /// Borrow the isolated visits proved so far, including on incomplete replay.
    pub(crate) fn contacts(&self) -> &[C] {
        self.contacts.as_deref().unwrap_or_default()
    }

    /// Obtain exclusive contact records for tangent replay. Detach only
    /// if another result shares them. A refused copy leaves both unchanged.
    pub(super) fn contacts_mut(&mut self) -> Classification<&mut [C]>
    where
        C: Clone,
    {
        decided!(crate::policy::decided_after_work(()));
        let Some(owner) = &mut self.contacts else {
            return Classification::Decided(&mut []);
        };
        if !owner.is_unique() {
            *owner = decided!(crate::storage::share_slice(owner.iter().cloned()));
        }
        Classification::Decided(triomphe::Arc::get_mut(owner).expect("exclusive contact owner"))
    }

    /// Replace the isolated events after range or diagonal filtering.
    /// Refusal preserves the original list and all component evidence.
    pub(super) fn replace_contacts(&mut self, contacts: Vec<C>) -> Classification<()> {
        self.contacts = decided!(shared_events(contacts));
        Classification::Decided(())
    }

    /// Borrow certified overlap ranges in operand order. The first
    /// range belongs to the parallel in a mixed query.
    pub(crate) fn overlaps(&self) -> &[RationalBezierIntersectionOverlap2] {
        self.overlaps.as_deref().unwrap_or_default()
    }

    /// Borrow every retained point family, including free parameter axes.
    pub(crate) fn parameter_components(&self) -> &[P] {
        self.supplement
            .as_ref()
            .map_or(&[], |s| &s.parameter_components)
    }

    /// Borrow the selected parameter correspondences for exact overlap queries.
    pub(crate) fn component_overlaps(&self) -> &[BezierParameterComponentOverlap2] {
        self.supplement
            .as_ref()
            .map_or(&[], |s| &s.component_overlaps)
    }

    /// Whether the known contacts and components exhaust the requested domain.
    pub(crate) fn is_complete(&self) -> bool {
        self.pending().is_empty()
    }

    /// Each entry requires an incomplete-replay blocker even when the
    /// current query already has certified contacts or correspondences.
    fn pending(&self) -> &[PendingReplay] {
        self.supplement.as_ref().map_or(&[], |s| &s.pending)
    }
}

/// Residual elimination data and component evidence used to replay parallel/rational incidence on
/// the selected branch.
pub(super) struct BezierParallelIntersectionCandidateSystem2 {
    /// Unpaired projected roots or the status of the residual elimination.
    pub(in crate::bezier_offset) candidates: CurveIntersectionCandidates2,
    /// Reduced bivariate equations when component removal supplies a residual system for replay.
    pub(in crate::bezier_offset) replay_equations: Option<[BivariatePolynomial; 2]>,
    /// Nonempty oriented ranges ready for direct publication after replay.
    pub(super) overlaps: Option<triomphe::Arc<[RationalBezierIntersectionOverlap2]>>,
    /// Selected component equations and witnesses accompanying the ranges.
    pub(super) component_overlaps: Vec<BezierParameterComponentOverlap2>,
    /// Pairs on selected components that require point and tangent replay.
    pub(super) selected_pairs: Vec<BezierParallelIntersectionParameterPair2>,
    /// Rejected branch events to exclude from the residual projections.
    pub(super) excluded_pairs: Vec<BezierParallelIntersectionParameterPair2>,
}

/// Paired source coordinates of a candidate event, before selected-branch replay.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct BezierParallelIntersectionParameterPair2 {
    /// Parameter in the first (analytic parallel) source chart.
    pub(in crate::bezier_offset) parallel_parameter: BezierParameter2,
    /// Corresponding parameter in the second operand's source chart.
    pub(in crate::bezier_offset) other_parameter: BezierParameter2,
}

impl BezierParallelIntersectionParameterPair2 {
    /// Keep the two parameters of each isolated visit together, even when
    /// several visits share an affine point. Refuse unavailable staging space
    /// before copying the parameters. The caller checks replay completeness.
    fn from_rational_contacts(
        contacts: &RationalBezierIntersectionContacts2,
    ) -> Classification<Vec<Self>> {
        let isolated = contacts.isolated_contacts();
        let mut pairs = decided!(crate::storage::workspace(isolated.len()));
        pairs.extend(isolated.iter().map(|contact| Self {
            parallel_parameter: contact.first_parameter().clone(),
            other_parameter: contact.second_parameter().clone(),
        }));
        crate::policy::decided_after_work(pairs)
    }
}

impl BezierParallelIntersectionCandidateSystem2 {
    /// Starts residual replay with the supplied projection and optional reduced equations.
    pub(super) fn projected(
        candidates: CurveIntersectionCandidates2,
        replay_equations: Option<[BivariatePolynomial; 2]>,
    ) -> Self {
        Self {
            candidates,
            replay_equations,
            overlaps: None,
            component_overlaps: Vec::new(),
            selected_pairs: Vec::new(),
            excluded_pairs: Vec::new(),
        }
    }

    /// A rational image in the parallel's own parameter chart certifies
    /// both the overlap and any isolated pairs outside its correspondence.
    /// Replay those pairs on the selected branch without further elimination.
    /// Decline when no overlap is proved. Reserve the shared range once
    /// before returning the system. Work or storage refusal stops discovery.
    pub(super) fn rational_overlap(
        image: &RationalBezier2,
        other: &RationalBezier2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        let Some(contacts) = decided!(
            crate::policy::optional_predicate(
                image.intersection_contacts_classified(other, policy)?
            ),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let Some(overlap) = contacts.overlap() else {
            return Ok(Classification::Decided(None));
        };
        let component_pairs = decided!(
            BezierParallelIntersectionParameterPair2::from_rational_contacts(&contacts),
            Ok
        );
        Ok(Classification::Decided(Some(Self {
            candidates: CurveIntersectionCandidates2::NoIntersection,
            replay_equations: None,
            overlaps: decided!(shared_events([overlap.clone()]), Ok),
            component_overlaps: Vec::new(),
            selected_pairs: component_pairs,
            excluded_pairs: Vec::new(),
        })))
    }
}

/// One exactly replayed contact between an analytic parallel and a rational Bezier.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierParallelIntersectionContact2 {
    /// Parameter of the source whose selected normal gives the incident parallel point.
    pub(in crate::bezier_offset) parallel_parameter: BezierParameter2,
    /// Rational operand parameter paired with the selected parallel point.
    pub(in crate::bezier_offset) other_parameter: BezierParameter2,
    /// Retained exact construction of the common affine point.
    pub(in crate::bezier_offset) point: crate::CurvePoint2,
    /// Whether replay established transversality. A missing proof leaves this false.
    pub(in crate::bezier_offset) certified_transverse: bool,
    /// Sign of the ordered tangent determinant in the queried parameter directions, when decided.
    pub(in crate::bezier_offset) tangent_cross_sign: Option<RealSign>,
    /// Sign of the tangent inner product in those directions, when decided independently.
    pub(in crate::bezier_offset) tangent_dot_sign: Option<RealSign>,
}

impl BezierParallelIntersectionContact2 {
    /// Returns the replayed tangent inner-product sign for orientation checks.
    #[cfg(test)]
    pub(crate) const fn tangent_dot_sign(&self) -> Option<RealSign> {
        self.tangent_dot_sign
    }

    /// Returns the exact parameter on the analytic parallel.
    pub const fn parallel_parameter(&self) -> &BezierParameter2 {
        &self.parallel_parameter
    }

    /// Returns the exact parameter on the rational Bezier.
    pub const fn other_parameter(&self) -> &BezierParameter2 {
        &self.other_parameter
    }

    /// Returns retained affine point evidence evaluated on the rational Bezier.
    pub const fn point(&self) -> &crate::CurvePoint2 {
        &self.point
    }

    /// Returns whether exact first derivatives certify a transverse contact.
    pub const fn is_certified_transverse(&self) -> bool {
        self.certified_transverse
    }

    /// Returns the certified sign of the analytic-parallel tangent crossed
    /// with the rational-curve tangent, when exact replay decided it.
    pub const fn tangent_cross_sign(&self) -> Option<RealSign> {
        self.tangent_cross_sign
    }
}

/// One exact positive-dimensional parameter component with zero-dimensional image.
///
/// A missing parameter means that every parameter in that operand's authored
/// domain maps to `point`; at least one parameter is always missing. This
/// keeps collapsed or constant curves out of positive-length overlap evidence
/// while retaining their complete parameter solution set.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierParallelIntersectionParameterComponent2 {
    /// Fixed source coordinate on the parallel, or all parameters of its queried domain.
    pub(in crate::bezier_offset) parallel_parameter: Option<BezierParameter2>,
    /// Fixed coordinate on the rational curve, or all parameters of its queried domain.
    pub(in crate::bezier_offset) other_parameter: Option<BezierParameter2>,
    /// Common exact image of all parameter pairs in this component.
    pub(in crate::bezier_offset) point: crate::CurvePoint2,
}

impl BezierParallelIntersectionParameterComponent2 {
    /// Checks whether both operand domains map entirely to the recorded point.
    #[cfg(test)]
    pub(crate) const fn is_entire_parameter_square(&self) -> bool {
        self.parallel_parameter.is_none() && self.other_parameter.is_none()
    }

    /// Pairs one parallel parameter with the entire rational operand at the certified point.
    pub(super) fn fixed_parallel_parameter(
        parallel_parameter: BezierParameter2,
        point: Point2,
    ) -> Self {
        Self {
            parallel_parameter: Some(parallel_parameter),
            other_parameter: None,
            point: crate::CurvePoint2::from(point),
        }
    }

    /// Pairs the entire parallel domain with one parameter on the rational operand.
    pub(super) fn fixed_other_parameter(other_parameter: BezierParameter2, point: Point2) -> Self {
        Self {
            parallel_parameter: None,
            other_parameter: Some(other_parameter),
            point: crate::CurvePoint2::from(point),
        }
    }

    /// Retains the full Cartesian product of two domains with the same point image.
    pub(super) fn entire_parameter_square(point: Point2) -> Self {
        Self {
            parallel_parameter: None,
            other_parameter: None,
            point: crate::CurvePoint2::from(point),
        }
    }

    /// Returns the fixed analytic-parallel parameter, or `None` when every
    /// parallel parameter belongs to this component.
    pub const fn parallel_parameter(&self) -> Option<&BezierParameter2> {
        self.parallel_parameter.as_ref()
    }

    /// Returns the fixed rational-curve parameter, or `None` when every
    /// rational-curve parameter belongs to this component.
    pub const fn other_parameter(&self) -> Option<&BezierParameter2> {
        self.other_parameter.as_ref()
    }

    /// Returns retained exact evidence for the component's single image point.
    pub const fn point(&self) -> &crate::CurvePoint2 {
        &self.point
    }
}

/// Selected contacts between an analytic parallel and a rational curve.
/// Each isolated visit retains the exact image on the rational operand.
pub(crate) type BezierParallelIntersectionSet2 = ParallelIntersectionSet2<
    BezierParallelIntersectionContact2,
    BezierParallelIntersectionParameterComponent2,
>;

/// Combines equality on two axes in source order. A mismatch rules out the
/// pair even if ordinary equality on the other axis is undecided. A denied
/// comparison stops the scan, including when a scalar fallback lost its reason.
pub(super) fn parameter_pair_equality(
    first: Classification<bool>,
    second: impl FnOnce() -> CurveResult<Classification<bool>>,
) -> CurveResult<Classification<bool>> {
    let first = crate::policy::classification_after_work(first);
    if let Classification::Uncertain(reason) = first
        && reason.is_resource_failure()
    {
        return Ok(Classification::Uncertain(reason));
    }
    let second = crate::policy::classification_after_work(second()?);
    Ok(match (first, second) {
        (_, Classification::Uncertain(reason)) if reason.is_resource_failure() => {
            Classification::Uncertain(reason)
        }
        (Classification::Decided(false), _) | (_, Classification::Decided(false)) => {
            Classification::Decided(false)
        }
        (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
            Classification::Uncertain(reason)
        }
        (Classification::Decided(true), Classification::Decided(true)) => {
            Classification::Decided(true)
        }
    })
}

/// Pin the two-axis truth table and the evaluation boundary for a retryable stop.
#[test]
fn parameter_pair_equality_preserves_resource_failures_on_either_axis() {
    use Classification::{Decided, Uncertain};
    use UncertaintyReason::{BudgetExhausted, Ordering, StorageUnavailable};

    for failure in [BudgetExhausted, StorageUnavailable] {
        assert_eq!(
            parameter_pair_equality(Uncertain(failure), || panic!(
                "replay continued after denial"
            ))
            .unwrap(),
            Uncertain(failure)
        );
        for first in [Decided(true), Decided(false), Uncertain(Ordering)] {
            assert_eq!(
                parameter_pair_equality(first, || Ok(Uncertain(failure))).unwrap(),
                Uncertain(failure)
            );
        }
    }
    for (first, second, expected) in [
        (Decided(false), Uncertain(Ordering), Decided(false)),
        (Uncertain(Ordering), Decided(false), Decided(false)),
        (Decided(true), Uncertain(Ordering), Uncertain(Ordering)),
        (Uncertain(Ordering), Decided(true), Uncertain(Ordering)),
        (Decided(true), Decided(true), Decided(true)),
    ] {
        assert_eq!(
            parameter_pair_equality(first, || Ok(second)).unwrap(),
            expected
        );
    }
}

/// Tests exact equality on both axes against previously replayed mixed contacts. Ordinary
/// uncertainty matters only if a match remains possible. A resource failure stops the scan.
pub(super) fn parallel_contact_pair_is_retained(
    contacts: &[BezierParallelIntersectionContact2],
    pair: &BezierParallelIntersectionParameterPair2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let mut uncertain = None;
    for contact in contacts {
        match parameter_pair_equality(
            contact
                .parallel_parameter
                .same_value(&pair.parallel_parameter, policy)?,
            || {
                contact
                    .other_parameter
                    .same_value(&pair.other_parameter, policy)
            },
        )? {
            Classification::Decided(true) => return Ok(Classification::Decided(true)),
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => uncertain = Some(reason),
        }
    }
    Ok(uncertain.map_or(Classification::Decided(false), Classification::Uncertain))
}

/// Checks whether both source parameters coincide with the same retained parallel-pair contact
/// under the supplied policy.
pub(super) fn parallel_pair_contact_parameters_are_retained(
    contacts: &[BezierParallelPairIntersectionContact2],
    first_parameter: &CurveParameter2,
    second_parameter: &CurveParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    Ok(
        retained_parallel_pair_contact_index(contacts, first_parameter, second_parameter, policy)?
            .map(|index| index.is_some()),
    )
}

/// Finds the first retained pair equal on both axes. A proven mismatch on either axis
/// excludes that contact if ordinary equality on the other axis was undecided.
/// Resource failures on either axis propagate immediately.
fn retained_parallel_pair_contact_index(
    contacts: &[BezierParallelPairIntersectionContact2],
    first_parameter: &CurveParameter2,
    second_parameter: &CurveParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<usize>>> {
    let mut uncertain = None;
    for (index, contact) in contacts.iter().enumerate() {
        match parameter_pair_equality(
            contact
                .first_parameter
                .same_value(first_parameter, policy)?,
            || {
                contact
                    .second_parameter
                    .same_value(second_parameter, policy)
            },
        )? {
            Classification::Decided(true) => return Ok(Classification::Decided(Some(index))),
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => uncertain = Some(reason),
        }
    }
    Ok(uncertain.map_or(Classification::Decided(None), Classification::Uncertain))
}

/// Reconciles independent orientation evidence for the same parameters on the same
/// ordered incident branches. An unmatched or undecided pair leaves the slice intact.
pub(super) fn merge_matching_parallel_pair_contact(
    contacts: &mut [BezierParallelPairIntersectionContact2],
    replayed: &BezierParallelPairIntersectionContact2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let index = decided!(
        retained_parallel_pair_contact_index(
            contacts,
            replayed.first_parameter(),
            replayed.second_parameter(),
            policy,
        )?,
        Ok
    );
    let Some(index) = index else {
        return Ok(Classification::Decided(false));
    };
    let retained = &mut contacts[index];
    let contradictory =
        |a: Option<RealSign>, b: Option<RealSign>| matches!((a, b), (Some(a), Some(b)) if a != b);
    let cross = retained.tangent_cross_sign.or(replayed.tangent_cross_sign);
    let transverse = retained.certified_transverse || replayed.certified_transverse;
    if contradictory(retained.tangent_cross_sign, replayed.tangent_cross_sign)
        || contradictory(retained.tangent_dot_sign, replayed.tangent_dot_sign)
        || (transverse && cross == Some(RealSign::Zero))
    {
        return Err(CurveError::Topology(
            "duplicate parallel contact has conflicting tangent evidence".to_owned(),
        ));
    }
    retained.certified_transverse = transverse;
    retained.tangent_cross_sign = cross;
    retained.tangent_dot_sign = retained.tangent_dot_sign.or(replayed.tangent_dot_sign);
    Ok(Classification::Decided(true))
}

/// Combines retained component events with replayed isolated contacts through
/// the same exact deduplication and completeness authority on every domain.
pub(super) fn extend_parallel_pair_contacts(
    result: Classification<BezierParallelPairIntersectionSet2>,
    retained_contacts: Vec<BezierParallelPairIntersectionContact2>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelPairIntersectionSet2>> {
    match result {
        Classification::Decided(intersections) if !retained_contacts.is_empty() => {
            merge_parallel_pair_intersection_sets(
                intersections,
                decided!(
                    BezierParallelPairIntersectionSet2::complete(retained_contacts, []),
                    Ok
                ),
                policy,
            )
        }
        result => Ok(result),
    }
}

/// Append structurally new records in discovery order. Keep existing
/// repetitions on the first side. Callers discard the private buffer if
/// growth fails, before publishing any of the accumulated evidence.
pub(super) fn append_evidence<T: PartialEq>(
    first: &mut Vec<T>,
    second: impl IntoIterator<Item = T>,
) -> Classification<()> {
    for item in second {
        if !first.contains(&item) {
            decided!(crate::storage::push(first, item));
        }
    }
    crate::policy::decided_after_work(())
}

/// Merge borrowed result slices without mutating another replay's snapshot.
fn merge_evidence<T: Clone + PartialEq>(first: &[T], second: &[T]) -> Classification<Vec<T>> {
    let mut merged = decided!(crate::storage::copy(first));
    decided!(append_evidence(&mut merged, second.iter().cloned()));
    Classification::Decided(merged)
}

/// Combine results for the same ordered operands. Duplicate visits share
/// complementary tangent evidence. A possible duplicate or residual query
/// keeps the result incomplete without erasing certified families. Keep
/// distinct residual systems in input order without mixing their axes.
pub(super) fn merge_parallel_pair_intersection_sets(
    first: BezierParallelPairIntersectionSet2,
    second: BezierParallelPairIntersectionSet2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelPairIntersectionSet2>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let mut pending = decided!(crate::storage::copy(first.pending()), Ok);
    decided!(
        crate::storage::reserve_for_append(&mut pending, second.pending().len()),
        Ok
    );
    pending.extend_from_slice(second.pending());
    let mut contacts = decided!(crate::storage::copy(first.contacts()), Ok);
    for contact in second.contacts() {
        match merge_matching_parallel_pair_contact(&mut contacts, contact, policy)? {
            Classification::Decided(true) => continue,
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                decided!(
                    crate::storage::push(&mut pending, PendingReplay::ContactEquality(reason)),
                    Ok
                );
            }
        }
        decided!(crate::storage::push(&mut contacts, contact.clone()), Ok);
    }
    let overlaps = decided!(merge_evidence(first.overlaps(), second.overlaps()), Ok);
    let components = decided!(
        merge_evidence(first.parameter_components(), second.parameter_components()),
        Ok
    );
    let maps = decided!(
        merge_evidence(first.component_overlaps(), second.component_overlaps()),
        Ok
    );
    Ok(BezierParallelPairIntersectionSet2::from_shared(
        decided!(shared_events(contacts), Ok),
        decided!(shared_events(overlaps), Ok),
        components,
        maps,
        pending,
    ))
}

/// Tests membership on the selected correspondence, checking both closure ranges, the exact
/// mapped parameter, and ownership of paired endpoints.
pub(super) fn parallel_parameter_pair_is_on_overlap_correspondence(
    overlap: &RationalBezierIntersectionOverlap2,
    correspondence: &RationalBezierOverlapParameterCorrespondence2,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    for (parameter, range) in [
        (first_parameter, overlap.first_range()),
        (second_parameter, overlap.second_range()),
    ] {
        match overlap_parameter_is_in_range(&parameter.clone().into(), range, true, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(false)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let mapped = match correspondence.map_first_to_second(
        first_parameter,
        overlap.first_range(),
        overlap.second_range(),
        policy,
    )? {
        Classification::Decided(Some(mapped)) => mapped,
        Classification::Decided(None) => return Ok(Classification::Decided(false)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    match mapped.same_value(second_parameter, policy)? {
        Classification::Decided(false) => Ok(Classification::Decided(false)),
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        Classification::Decided(true) => {
            for (boundary, included) in [
                (overlap.first_range().start(), overlap.includes_start()),
                (overlap.first_range().end(), overlap.includes_end()),
            ] {
                match first_parameter.same_value(boundary, policy)? {
                    Classification::Decided(true) => {
                        return Ok(Classification::Decided(included));
                    }
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            Ok(Classification::Decided(true))
        }
    }
}

/// Recognizes paired limits of retained overlap ranges, including open limits. Each limit must
/// match on both axes of the same overlap.
pub(super) fn parallel_parameter_pair_is_overlap_boundary(
    overlaps: &[RationalBezierIntersectionOverlap2],
    parallel_parameter: &BezierParameter2,
    other_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let mut uncertain = None;
    for overlap in overlaps {
        for (parallel_boundary, other_boundary) in [
            (
                overlap.first_range().start(),
                overlap.second_range().start(),
            ),
            (overlap.first_range().end(), overlap.second_range().end()),
        ] {
            match parameter_pair_equality(
                parallel_parameter.same_value(parallel_boundary, policy)?,
                || other_parameter.same_value(other_boundary, policy),
            )? {
                Classification::Decided(true) => return Ok(Classification::Decided(true)),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => uncertain = Some(reason),
            }
        }
    }
    Ok(uncertain.map_or(Classification::Decided(false), Classification::Uncertain))
}

/// Tests membership in the excluded component pairs. Returns uncertainty when no match was
/// established and a possible pair remains unresolved.
pub(super) fn parallel_parameter_pair_is_excluded(
    excluded: &[BezierParallelIntersectionParameterPair2],
    parallel_parameter: &BezierParameter2,
    other_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let mut uncertain = None;
    for pair in excluded {
        match parameter_pair_equality(
            parallel_parameter.same_value(&pair.parallel_parameter, policy)?,
            || other_parameter.same_value(&pair.other_parameter, policy),
        )? {
            Classification::Decided(true) => return Ok(Classification::Decided(true)),
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => uncertain = Some(reason),
        }
    }
    Ok(uncertain.map_or(Classification::Decided(false), Classification::Uncertain))
}

/// Exchanges parameter axes while keeping paired endpoint inclusion and relative orientation.
pub(super) fn swapped_parallel_overlap(
    overlap: &RationalBezierIntersectionOverlap2,
) -> RationalBezierIntersectionOverlap2 {
    RationalBezierIntersectionOverlap2::from_certified_parameters(
        overlap.second_range().start().clone(),
        overlap.second_range().end().clone(),
        overlap.first_range().start().clone(),
        overlap.first_range().end().clone(),
        overlap.orientation(),
        [overlap.includes_start(), overlap.includes_end()],
    )
}

/// Transposes a selected component together with its support variables, chart maps, witness
/// coordinates and fiber-root ranks. A refused support table, coefficient
/// row, chart or shared owner drops the entire transposed proof.
pub(super) fn swapped_parameter_component_overlap(
    overlap: &BezierParameterComponentOverlap2,
) -> CurveResult<BezierParameterComponentOverlap2> {
    let support =
        bivariate_swap_parameters(&overlap.support).map_err(|_| CurveError::StorageUnavailable)?;
    Ok(BezierParameterComponentOverlap2 {
        overlap: swapped_parallel_overlap(&overlap.overlap),
        parameter_charts: overlap
            .parameter_charts
            .as_ref()
            .map(|charts| {
                crate::storage::share(ParameterComponentAffineCharts2 {
                    to_source: [charts.to_source[1].clone(), charts.to_source[0].clone()],
                    to_local: [charts.to_local[1].clone(), charts.to_local[0].clone()],
                    overlap: swapped_parallel_overlap(&charts.overlap),
                })
            })
            .transpose()?,
        support: crate::storage::share(support)?,
        fiber_root_ranks: [overlap.fiber_root_ranks[1], overlap.fiber_root_ranks[0]],
        witness: BezierParallelIntersectionParameterPair2 {
            parallel_parameter: overlap.witness.other_parameter.clone(),
            other_parameter: overlap.witness.parallel_parameter.clone(),
        },
    })
}

/// Recognizes full unit-domain overlap for structurally identical or reversed sources. Reversal
/// negates the signed distance. An unrecognized comparison leaves the general overlap query
/// available.
pub(super) fn structural_parallel_overlap(
    first: &BezierParallel2,
    second: &BezierParallel2,
    policy: &CurveContext,
) -> CurveResult<Option<RationalBezierIntersectionOverlap2>> {
    let unit_overlap = |orientation, second_start, second_end| {
        RationalBezierIntersectionOverlap2::from_certified_parameters(
            BezierParameter2::Exact(Real::zero()),
            BezierParameter2::Exact(Real::one()),
            BezierParameter2::Exact(second_start),
            BezierParameter2::Exact(second_end),
            orientation,
            [true, true],
        )
    };
    if first.source() == second.source()
        && matches!(
            compare_reals(first.distance(), second.distance(), policy),
            Some(std::cmp::Ordering::Equal)
        )
    {
        return Ok(Some(unit_overlap(
            CurveOverlapOrientation2::Same,
            Real::zero(),
            Real::one(),
        )));
    }
    if first.source().is_reversal_of(second.source())
        && matches!(
            compare_reals(first.distance(), &-second.distance().clone(), policy),
            Some(std::cmp::Ordering::Equal)
        )
    {
        return Ok(Some(unit_overlap(
            CurveOverlapOrientation2::Reversed,
            Real::one(),
            Real::zero(),
        )));
    }
    Ok(None)
}

/// How a shared rational source image contributes to the selected signed parallels.
pub(super) enum CertifiedParallelSourceOverlapKind2 {
    /// The source contact classification yielded no positive-length overlap.
    None,
    /// Signed distances agree along the oriented source correspondence.
    Selected(
        /// Paired source ranges with their orientation and endpoint ownership.
        RationalBezierIntersectionOverlap2,
    ),
    /// The signed distances disagree on the source correspondence. Other parameter pairs still
    /// require replay.
    Excluded,
}

/// Source-overlap classification and isolated source events to test on the selected parallels.
pub(super) struct CertifiedParallelSourceOverlap2 {
    /// Disposition of the positive-length source correspondence under signed normal selection.
    pub(in crate::bezier_offset) kind: CertifiedParallelSourceOverlapKind2,
    /// Paired isolated source contacts retained for separate selected-branch replay.
    pub(in crate::bezier_offset) contacts: Vec<BezierParallelIntersectionParameterPair2>,
}

impl CertifiedParallelSourceOverlap2 {
    /// Records the supplied source-overlap disposition with no isolated source pairs.
    pub(super) fn without_contacts(kind: CertifiedParallelSourceOverlapKind2) -> Self {
        Self {
            kind,
            contacts: Vec::new(),
        }
    }

    /// Borrows the overlap ranges when normal selection certified the shared branch.
    pub(super) fn selected_overlap(&self) -> Option<&RationalBezierIntersectionOverlap2> {
        match &self.kind {
            CertifiedParallelSourceOverlapKind2::Selected(overlap) => Some(overlap),
            CertifiedParallelSourceOverlapKind2::None
            | CertifiedParallelSourceOverlapKind2::Excluded => None,
        }
    }
}

/// Classifies rational source incidence before comparing signed offsets in a common traversal.
/// Incomplete source replay gives boundary uncertainty. Unresolved distance comparison gives sign
/// uncertainty.
pub(super) fn certified_parallel_source_overlap(
    first: &BezierParallel2,
    second: &BezierParallel2,
    policy: &CurveContext,
) -> CurveResult<Classification<CertifiedParallelSourceOverlap2>> {
    let first_source = first.source().to_rational_bezier()?;
    let second_source = second.source().to_rational_bezier()?;
    let contacts = decided!(
        first_source.intersection_contacts_classified(&second_source, policy)?,
        Ok
    );
    let isolated = decided!(
        BezierParallelIntersectionParameterPair2::from_rational_contacts(&contacts),
        Ok
    );
    let overlap = match contacts {
        RationalBezierIntersectionContacts2::Overlap(overlap)
        | RationalBezierIntersectionContacts2::ContactsAndOverlap { overlap, .. } => Some(overlap),
        RationalBezierIntersectionContacts2::NoIntersection
        | RationalBezierIntersectionContacts2::Contacts(_) => None,
        RationalBezierIntersectionContacts2::Incomplete { .. }
        | RationalBezierIntersectionContacts2::DegenerateResultant => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
    };
    let Some(overlap) = overlap else {
        return Ok(Classification::Decided(CertifiedParallelSourceOverlap2 {
            kind: CertifiedParallelSourceOverlapKind2::None,
            contacts: isolated,
        }));
    };
    let second_distance = match overlap.orientation() {
        CurveOverlapOrientation2::Same => second.distance().clone(),
        CurveOverlapOrientation2::Reversed => -second.distance().clone(),
    };
    Ok(
        match compare_reals(first.distance(), &second_distance, policy) {
            Some(std::cmp::Ordering::Equal) => {
                Classification::Decided(CertifiedParallelSourceOverlap2 {
                    kind: CertifiedParallelSourceOverlapKind2::Selected(overlap),
                    contacts: isolated,
                })
            }
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Greater) => {
                Classification::Decided(CertifiedParallelSourceOverlap2 {
                    kind: CertifiedParallelSourceOverlapKind2::Excluded,
                    contacts: isolated,
                })
            }
            None => Classification::Uncertain(UncertaintyReason::RealSign),
        },
    )
}

/// Lift mixed replay to two parallels. Exchanging operands negates the
/// tangent determinant and transposes component proofs and residual axes.
/// An unchanged chart shares the ordinary overlap list. Failed storage or
/// a refused support exchange withholds the whole result.
pub(super) fn parallel_pair_set_from_parallel_rational(
    result: BezierParallelIntersectionSet2,
    swapped: bool,
) -> CurveResult<Classification<BezierParallelPairIntersectionSet2>> {
    let contacts = decided!(
        shared_events(result.contacts().iter().map(|contact| {
            let (first_parameter, second_parameter) = if swapped {
                (
                    contact.other_parameter.clone(),
                    contact.parallel_parameter.clone(),
                )
            } else {
                (
                    contact.parallel_parameter.clone(),
                    contact.other_parameter.clone(),
                )
            };
            BezierParallelPairIntersectionContact2 {
                first_parameter: first_parameter.into(),
                second_parameter: second_parameter.into(),
                certified_transverse: contact.certified_transverse,
                tangent_cross_sign: contact.tangent_cross_sign.map(|sign| {
                    if swapped {
                        match sign {
                            RealSign::Positive => RealSign::Negative,
                            RealSign::Negative => RealSign::Positive,
                            RealSign::Zero => RealSign::Zero,
                        }
                    } else {
                        sign
                    }
                }),
                tangent_dot_sign: contact.tangent_dot_sign,
            }
        })),
        Ok
    );
    let overlaps = if swapped {
        decided!(
            shared_events(result.overlaps().iter().map(swapped_parallel_overlap)),
            Ok
        )
    } else {
        result.overlaps.clone()
    };
    let mut components = decided!(
        crate::storage::workspace(result.parameter_components().len()),
        Ok
    );
    for component in result.parameter_components() {
        let mut first_parameter = component.parallel_parameter.clone();
        let mut second_parameter = component.other_parameter.clone();
        if swapped {
            std::mem::swap(&mut first_parameter, &mut second_parameter);
        }
        components.push(BezierParallelPairIntersectionParameterComponent2 {
            first_parameter,
            second_parameter,
            point: component.point.clone(),
        });
    }
    let maps = if swapped {
        decided!(
            crate::storage::collect_exact(
                result
                    .component_overlaps()
                    .iter()
                    .map(swapped_parameter_component_overlap)
            )?,
            Ok
        )
    } else {
        decided!(crate::storage::copy(result.component_overlaps()), Ok)
    };
    let mut pending = decided!(crate::storage::workspace(result.pending().len()), Ok);
    pending.extend(result.pending().iter().cloned().map(|item| match item {
        PendingReplay::Projection(candidates) if swapped => {
            PendingReplay::Projection(candidates.swapped())
        }
        other => other,
    }));
    Ok(BezierParallelPairIntersectionSet2::from_shared(
        contacts, overlaps, components, maps, pending,
    ))
}

/// Transports tangent signs from rational self-contact replay using both parallel derivative
/// scale signs. A contradictory certified determinant is a topology error. A stationary or
/// unresolved scale supplies no additional tangent signs. A resource
/// refusal blocks replay before either sign is updated.
pub(super) fn rational_self_contact_on_parallel(
    parallel: &BezierParallel2,
    contact: &mut BezierParallelIntersectionContact2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    use crate::policy::optional_predicate;
    let first =
        decided!(
            optional_predicate(parallel.parallel_derivative_scale_sign(
                &contact.parallel_parameter.clone().into(),
                policy
            )?),
            Ok
        );
    let second = decided!(
        optional_predicate(
            parallel
                .parallel_derivative_scale_sign(&contact.other_parameter.clone().into(), policy)?
        ),
        Ok
    );
    let source = decided!(
        optional_predicate(parallel.source_tangent_pair_cross_and_dot_signs(
            &contact.parallel_parameter,
            parallel,
            &contact.other_parameter,
            policy
        )?),
        Ok
    );
    let tangent_relation = match (first, second, source) {
        (
            Some(first @ (RealSign::Positive | RealSign::Negative)),
            Some(second @ (RealSign::Positive | RealSign::Negative)),
            Some((cross, dot)),
        ) => {
            let scale = product_sign(first, second);
            Some((product_sign(cross, scale), product_sign(dot, scale)))
        }
        _ => None,
    };
    if let (Some(rational_cross), Some((parallel_cross, _))) =
        (contact.tangent_cross_sign, tangent_relation)
        && rational_cross != parallel_cross
    {
        return Err(CurveError::Topology(
            "an exact rational parallel self-contact changed tangent orientation".to_owned(),
        ));
    }
    contact.tangent_cross_sign = contact
        .tangent_cross_sign
        .or(tangent_relation.map(|relation| relation.0));
    contact.tangent_dot_sign = tangent_relation.map(|relation| relation.1);
    Ok(crate::policy::decided_after_work(()))
}

/// Replays tangent orientation at both parameters of each rational self-contact before returning
/// parallel-pair evidence.
pub(super) fn parallel_pair_set_from_rational_self_contacts(
    parallel: &BezierParallel2,
    result: RationalBezierIntersectionContacts2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelPairIntersectionSet2>> {
    let mut result = decided!(parallel_set_from_rational_contacts(result), Ok);
    for contact in decided!(result.contacts_mut(), Ok) {
        decided!(
            rational_self_contact_on_parallel(parallel, contact, policy)?,
            Ok
        );
    }
    parallel_pair_set_from_parallel_rational(result, false)
}

/// Retain rational points, crossings and overlaps in parallel/rational order.
/// Preserve both projection lists on incomplete replay. No rational event
/// supplies a tangent inner-product sign. A refused list ends the query.
pub(super) fn parallel_set_from_rational_contacts(
    result: RationalBezierIntersectionContacts2,
) -> Classification<BezierParallelIntersectionSet2> {
    let contacts = decided!(shared_events(result.isolated_contacts().iter().map(
        |contact| BezierParallelIntersectionContact2 {
            parallel_parameter: contact.first_parameter().clone(),
            other_parameter: contact.second_parameter().clone(),
            point: contact.point().clone(),
            certified_transverse: contact.is_certified_transverse(),
            tangent_cross_sign: contact.tangent_cross_sign(),
            tangent_dot_sign: None,
        }
    )));
    let overlaps = decided!(shared_events(result.overlap().cloned()));
    let residual = match result {
        RationalBezierIntersectionContacts2::Incomplete { candidates, .. } => {
            Some(decided!(candidates.into_fixed_projections()))
        }
        RationalBezierIntersectionContacts2::DegenerateResultant => {
            Some(CurveIntersectionCandidates2::DegenerateResultant)
        }
        _ => None,
    };
    BezierParallelIntersectionSet2::from_shared(
        contacts,
        overlaps,
        Vec::new(),
        Vec::new(),
        decided!(PendingReplay::from_projection(residual)),
    )
}

impl std::fmt::Debug for BezierParallel2 {
    /// Formats the defining source and signed distance without expanding derived evidence.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("BezierParallel2")
            .field("source", self.source())
            .field("distance", &self.data.distance)
            .finish()
    }
}

/// Two replay paths can certify different tangent facts for the same selected parameters.
#[cfg(test)]
#[test]
fn duplicate_parallel_pair_contacts_preserve_tangent_evidence() {
    let cross = BezierParallelPairIntersectionContact2 {
        first_parameter: BezierParameter2::Exact(Real::zero()).into(),
        second_parameter: BezierParameter2::Exact(Real::one()).into(),
        certified_transverse: true,
        tangent_cross_sign: Some(RealSign::Positive),
        tangent_dot_sign: None,
    };
    let dot = BezierParallelPairIntersectionContact2 {
        certified_transverse: false,
        tangent_cross_sign: None,
        tangent_dot_sign: Some(RealSign::Negative),
        ..cross.clone()
    };
    let set = |contact| {
        crate::test_support::decided(BezierParallelPairIntersectionSet2::complete([contact], []))
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (first, second) in [(&cross, &dot), (&dot, &cross)] {
            let Classification::Decided(result) = extend_parallel_pair_contacts(
                Classification::Decided(set(first.clone())),
                vec![second.clone()],
                &policy,
            )
            .unwrap() else {
                panic!("exact duplicate was unresolved")
            };
            assert!(result.is_complete());
            let [contact] = result.contacts() else {
                panic!("expected one contact")
            };
            assert_eq!(contact.first_parameter(), cross.first_parameter());
            assert_eq!(contact.second_parameter(), cross.second_parameter());
            assert!(contact.is_certified_transverse());
            assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Positive));
            assert_eq!(contact.tangent_dot_sign(), Some(RealSign::Negative));
        }
        let zero_cross = BezierParallelPairIntersectionContact2 {
            tangent_cross_sign: Some(RealSign::Zero),
            ..dot.clone()
        };
        let transverse_only = BezierParallelPairIntersectionContact2 {
            tangent_cross_sign: None,
            ..cross.clone()
        };
        for (first, inconsistent) in [
            (
                &cross,
                BezierParallelPairIntersectionContact2 {
                    tangent_cross_sign: Some(RealSign::Negative),
                    ..cross.clone()
                },
            ),
            (
                &dot,
                BezierParallelPairIntersectionContact2 {
                    tangent_dot_sign: Some(RealSign::Positive),
                    ..dot.clone()
                },
            ),
            (&zero_cross, transverse_only),
        ] {
            assert!(matches!(
                merge_parallel_pair_intersection_sets(
                    set(first.clone()),
                    set(inconsistent),
                    &policy
                ),
                Err(CurveError::Topology(_))
            ));
        }
    }
}

/// One finite-domain point family remains certified if another domain
/// still has unresolved projections. Preserve both pieces of evidence
/// in either input order without advertising a complete enumeration.
#[test]
fn parallel_pair_merge_preserves_partial_fibers() {
    let component = BezierParallelPairIntersectionParameterComponent2 {
        first_parameter: None,
        second_parameter: Some(BezierParameter2::Exact(Real::one())),
        point: Point2::from_values(2, 3).into(),
    };
    let pending = CurveIntersectionCandidates2::Candidates {
        first_parameters: vec![BezierParameter2::Exact(Real::zero())],
        second_parameters: vec![BezierParameter2::Exact(Real::one())],
    };
    let pending = crate::test_support::decided(pending.into_fixed_projections());
    let known = crate::test_support::decided(BezierParallelPairIntersectionSet2::publish(
        [],
        [],
        vec![component.clone()],
        Vec::new(),
        None,
    ));
    let partial = crate::test_support::decided(BezierParallelPairIntersectionSet2::publish(
        [],
        [],
        Vec::new(),
        Vec::new(),
        Some(pending.clone()),
    ));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        /// Target the point family buffer independently of projection storage.
        type Component = BezierParallelPairIntersectionParameterComponent2;
        let copy = crate::storage::refuse_workspace_for::<Component, _>(1, || {
            merge_parallel_pair_intersection_sets(known.clone(), partial.clone(), &policy)
        });
        let append = crate::storage::interrupt_growth::<Component, _>(0, None, || {
            merge_parallel_pair_intersection_sets(partial.clone(), known.clone(), &policy)
        });
        for denied in [copy, append] {
            assert!(matches!(
                denied,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
        }
        for (a, b) in [(&known, &partial), (&partial, &known)] {
            let result = crate::test_support::decided_ok(merge_parallel_pair_intersection_sets(
                a.clone(),
                b.clone(),
                &policy,
            ));
            assert!(!result.is_complete());
            assert!(!result.is_empty());
            assert_eq!(
                result.pending(),
                &[PendingReplay::Projection(pending.clone())]
            );
            assert_eq!(
                result.parameter_components(),
                std::slice::from_ref(&component)
            );
        }
    }
}

/// Merging two unresolved systems preserves both projections in input
/// order. Exchanging mixed operands swaps each pair of axes independently.
#[test]
fn parallel_pair_two_pending_projections() {
    use crate::test_support::{decided, decided_ok};
    let projection = |x, y| CurveIntersectionCandidates2::Candidates {
        first_parameters: vec![BezierParameter2::Exact(Real::from(x))],
        second_parameters: vec![BezierParameter2::Exact(Real::from(y))],
    };
    let mixed = |x, y| {
        decided(BezierParallelIntersectionSet2::publish(
            [],
            [],
            Vec::new(),
            Vec::new(),
            Some(decided(projection(x, y).into_fixed_projections())),
        ))
    };
    for swapped in [false, true] {
        let lift = |x, y| {
            decided_ok(parallel_pair_set_from_parallel_rational(
                mixed(x, y),
                swapped,
            ))
        };
        for second in [(1, 1), (1, 0)] {
            let expected = [(0, 1), second].map(|(x, y)| {
                let selected = if swapped {
                    projection(y, x)
                } else {
                    projection(x, y)
                };
                PendingReplay::Projection(decided(selected.into_fixed_projections()))
            });
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let result = decided_ok(merge_parallel_pair_intersection_sets(
                    lift(0, 1),
                    lift(second.0, second.1),
                    &policy,
                ));
                assert!(!result.is_complete());
                assert_eq!(result.pending(), expected);
                assert!(result.contacts().is_empty());
            }
        }
    }
}

/// Refuse the detached list and cancel while reserving it. A snapshot
/// keeps the original orientation even after the retry adds a dot sign.
#[test]
fn parallel_pair_shared_contact_replay_is_atomic() {
    use crate::test_support::decided;
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let contact = BezierParallelPairIntersectionContact2 {
        first_parameter: Real::zero().into(),
        second_parameter: Real::one().into(),
        certified_transverse: true,
        tangent_cross_sign: Some(RealSign::Positive),
        tangent_dot_sign: None,
    };
    let original = decided(BezierParallelPairIntersectionSet2::complete([contact], []));
    let mut copy = original.clone();
    let mut update = || {
        copy.contacts_mut().map(|contacts| {
            contacts[0].tangent_dot_sign = Some(RealSign::Zero);
        })
    };
    let refused = crate::storage::interrupt_owner::<[BezierParallelPairIntersectionContact2], _>(
        0,
        None,
        &mut update,
    );
    assert_eq!(
        refused,
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let token = CancellationToken::new();
    let stop = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let refused = crate::storage::interrupt_owner::<[BezierParallelPairIntersectionContact2], _>(
            0,
            Some(token.clone()),
            &mut update,
        );
        assert_eq!(
            refused,
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(stop.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(copy, original);
    decided(copy.contacts_mut())[0].tangent_dot_sign = Some(RealSign::Zero);
    assert_eq!(original.contacts()[0].tangent_dot_sign(), None);
    assert_eq!(copy.contacts()[0].tangent_dot_sign(), Some(RealSign::Zero));
    assert_eq!(
        copy.contacts()[0].tangent_cross_sign(),
        Some(RealSign::Positive)
    );
}

/// Refusing either residual axis or the final supplement withholds
/// the entire result. A larger attempt on the same inputs keeps both axes.
#[test]
fn parallel_pair_residual_owners_stop_publication() {
    use crate::test_support::decided;
    let query = || {
        parallel_set_from_rational_contacts(RationalBezierIntersectionContacts2::Incomplete {
            contacts: decided(crate::storage::share_slice([])),
            candidates: CurveIntersectionCandidates2::Candidates {
                first_parameters: vec![BezierParameter2::Exact(Real::one())],
                second_parameters: vec![BezierParameter2::Exact(Real::zero())],
            },
        })
    };
    for skip in 0..2 {
        assert_eq!(
            crate::storage::interrupt_owner::<[BezierParameter2], _>(skip, None, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    assert_eq!(
        crate::storage::interrupt_owner::<
            ParallelIntersectionSupplement2<BezierParallelIntersectionParameterComponent2>,
            _,
        >(0, None, query),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let result = decided(query());
    let [
        PendingReplay::Projection(CurveIntersectionCandidates2::Candidates {
            first_parameters,
            second_parameters,
        }),
    ] = result.pending()
    else {
        panic!("both residual axes must remain available")
    };
    assert_eq!(&**first_parameters, &[BezierParameter2::Exact(Real::one())]);
    assert_eq!(
        &**second_parameters,
        &[BezierParameter2::Exact(Real::zero())]
    );
}

/// A failed owner for the enclosing unit crossing must stop clipping.
/// Retrying the half interval retains the crossing at its closed end.
#[test]
fn parallel_pair_clipping_preserves_owner_failure() {
    let horizontal = QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::from_values(1, 0),
        Point2::from_values(2, 0),
    )
    .parallel_left(Real::one())
    .unwrap();
    let vertical = QuadraticBezier2::new(
        Point2::from_values(1, 0),
        Point2::from_values(1, 1),
        Point2::from_values(1, 2),
    )
    .parallel_left(Real::zero())
    .unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    let range = CurveParameterRange2::new_validated(Real::zero().into(), half.clone().into());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            horizontal.rational_parallel_pair_intersections(
                &vertical,
                Some([&range, &range]),
                &policy,
            )
        };
        let denied = crate::storage::interrupt_owner::<[BezierParallelPairIntersectionContact2], _>(
            0, None, run,
        );
        assert!(
            matches!(
                denied,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ),
            "{denied:?}"
        );
        let set = crate::test_support::decided_ok(run()).unwrap();
        assert!(set.is_complete());
        let [contact] = set.contacts() else {
            panic!("one midpoint crossing expected")
        };
        assert_eq!(contact.first_parameter(), &half.clone().into());
        assert_eq!(contact.second_parameter(), &half.clone().into());
        assert!(contact.is_certified_transverse());
    }
}
