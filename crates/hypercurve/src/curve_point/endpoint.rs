//! Lazy traversal endpoints, their retained evidence and strictly resolved projection cache.

use super::*;

use crate::curve::CurveRestrictedCarrier2;
use triomphe::{ArcBorrow, ArcUnion, ArcUnionBorrow};

/// Keep a traversal selector in the shared pointer's tag. Both choices own
/// the same kind of directed carrier. The first names the start, the second
/// the end. A detached point keeps both the definition and its projection alive.
#[derive(Clone, Debug)]
pub(crate) struct CurveEndpoint2(
    /// A single strong reference, tagged by traversal endpoint.
    ArcUnion<CurveRestrictedCarrier2, CurveRestrictedCarrier2>,
);

impl PartialEq for CurveEndpoint2 {
    /// The tagged pointer identifies shared storage. Separate allocations
    /// still compare by traversal selector and the defining fragment.
    fn eq(&self, other: &Self) -> bool {
        self.shares_storage(other)
            || (self.is_start() == other.is_start() && self.fragment() == other.fragment())
    }
}

impl CurveEndpoint2 {
    /// Borrow the common source without cloning the strong reference.
    pub(super) fn carrier(&self) -> ArcBorrow<'_, CurveRestrictedCarrier2> {
        match self.0.borrow() {
            ArcUnionBorrow::First(owner) | ArcUnionBorrow::Second(owner) => owner,
        }
    }

    /// Borrow the selected domain and support without resolving coordinates.
    pub(crate) fn fragment(&self) -> &crate::BezierSplitFragment2 {
        &self.carrier().get().fragment
    }

    /// Select the traversal start, independently of source reversal.
    pub(crate) fn is_start(&self) -> bool {
        self.0.is_first()
    }

    /// Fast positive identity requires both the allocation and the same tag.
    pub(super) fn shares_storage(&self, other: &Self) -> bool {
        ArcUnion::ptr_eq(&self.0, &other.0)
    }

    /// Separate start and end even when their coordinates coincide.
    pub(super) fn projection(&self) -> &std::sync::OnceLock<CurvePoint2> {
        &self.carrier().get().resolved[usize::from(!self.is_start())]
    }

    /// Reuse a strictly resolved point or attempt strict projection first. A more
    /// permissive caller can retry an ordinary decline. An exhausted attempt leaves the cache available for retry.
    pub(crate) fn resolve(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurvePoint2>>> {
        if let Some(point) = self.projection().get() {
            decided!(
                self.fragment().validate_endpoint(self.is_start(), policy)?,
                Ok
            );
            return Ok(Classification::Decided(Some(point.clone())));
        }
        let project = |attempt| {
            crate::bezier_region::curve_fragment_endpoint_point(
                self.fragment(),
                self.is_start(),
                attempt,
            )
        };
        let strict = policy.strict_counterpart();
        let result = project(&strict);
        match &result {
            Ok(Classification::Decided(Some(point))) => {
                let _ = self.projection().set(point.clone());
                return result;
            }
            Ok(classification) if classification.is_resource_failure() => return result,
            _ if *policy == strict => return result,
            _ => {}
        }
        project(policy)
    }

    /// Refine the resolved point or use its fragment enclosure after an ordinary
    /// projection decline. A resource refusal terminates the bounds query.
    pub(crate) fn bounds(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        match self.resolve(policy) {
            Ok(Classification::Decided(Some(point))) => {
                crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                    &point,
                    refinement_steps,
                    policy,
                )
            }
            Ok(Classification::Uncertain(reason)) if reason.is_resource_failure() => {
                Classification::Uncertain(reason)
            }
            Err(_) => Classification::Uncertain(UncertaintyReason::Predicate),
            _ => crate::policy::classification_after_work(
                crate::bezier_region::retained_fragment_query_bounds(self.fragment(), policy),
            ),
        }
    }
}

impl CurvePoint2 {
    /// Select one of the carrier's projection slots without evaluating it.
    pub(crate) fn from_endpoint(
        carrier: triomphe::Arc<crate::curve::CurveRestrictedCarrier2>,
        start: bool,
    ) -> Self {
        Self(CurvePointData2::Endpoint(CurveEndpoint2(if start {
            ArcUnion::from_first(carrier)
        } else {
            ArcUnion::from_second(carrier)
        })))
    }
}

impl crate::BezierSplitFragment2 {
    /// Admit the evidence used to identify a traversal endpoint without forcing its
    /// coordinates. Chord and selected-fiber fragments already store that point.
    pub(crate) fn validate_endpoint(
        &self,
        start: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        match self {
            Self::AlgebraicCuspSemicircle(circle) => Ok(circle.consume_policy(policy)),
            Self::AlgebraicChord(chord) => {
                decided!(policy.consume_retained_policy(chord.policy()), Ok);
                (if start { chord.start() } else { chord.end() }).validate_image(policy)
            }
            Self::SelectedFiber(fragment) => (if start {
                fragment.start_point()
            } else {
                fragment.end_point()
            })
            .validate_image(policy),
            Self::Materialized { .. }
            | Self::RetainedBezier { .. }
            | Self::AnalyticParallel(_)
            | Self::Polynomial(_) => Ok(Classification::Decided(())),
        }
    }
}
