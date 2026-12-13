//! Lazy traversal endpoints, their retained evidence and strictly resolved projection cache.

use super::*;

/// Lazy endpoint projection sharing its carrier definition. The carrier owns
/// no reverse reference, so cached points cannot create allocation cycles.
#[derive(Debug)]
pub(crate) struct CurveEndpoint2 {
    /// Directed boundary piece whose parameter chart selects the endpoint.
    pub(crate) fragment: std::sync::Arc<crate::BezierSplitFragment2>,
    /// Select the traversal start when true and the traversal end otherwise.
    pub(crate) start: bool,
    /// First endpoint successfully projected under the strict counterpart policy.
    resolved: std::sync::OnceLock<CurvePoint2>,
}

impl PartialEq for CurveEndpoint2 {
    /// Compare the selector and fragment definition independently of the projection cache.
    fn eq(&self, other: &Self) -> bool {
        self.start == other.start
            && (std::sync::Arc::ptr_eq(&self.fragment, &other.fragment)
                || self.fragment == other.fragment)
    }
}

impl CurveEndpoint2 {
    /// Reuse a strictly resolved point or attempt strict projection first. A more
    /// permissive caller can retry an ordinary decline. An exhausted attempt leaves the cache available for retry.
    pub(crate) fn resolve(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurvePoint2>>> {
        if let Some(point) = self.resolved.get() {
            decided!(self.fragment.validate_endpoint(self.start, policy)?, Ok);
            return Ok(Classification::Decided(Some(point.clone())));
        }
        let project = |attempt| {
            crate::bezier_region::curve_fragment_endpoint_point(&self.fragment, self.start, attempt)
        };
        let strict = policy.strict_counterpart();
        let result = project(&strict);
        match &result {
            Ok(Classification::Decided(Some(point))) => {
                let _ = self.resolved.set(point.clone());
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
                crate::bezier_region::retained_fragment_query_bounds(&self.fragment, policy),
            ),
        }
    }
}

impl CurvePoint2 {
    /// Share a fragment and select its traversal endpoint without projecting coordinates.
    pub(crate) fn from_endpoint(
        fragment: std::sync::Arc<crate::BezierSplitFragment2>,
        start: bool,
    ) -> Self {
        Self(CurvePointData2::Endpoint(std::sync::Arc::new(
            CurveEndpoint2 {
                fragment,
                start,
                resolved: std::sync::OnceLock::new(),
            },
        )))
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
