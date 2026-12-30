//! Intersections between the authored curves of two paths and the source pieces split at their incidences.

use std::sync::Arc;

use crate::curve_intersection::{CurveIntersectionContext, pair_decision, split_curve};
use crate::error::optional_exact_proof;
use crate::policy::resolve_certified_operation;
use crate::{
    Curve2, CurveContext, CurveIntersectionContact2, CurveIntersectionOverlap2,
    CurveIntersectionPairBlocker2, CurveIntersectionParameterComponent2, CurveOperation2,
    CurveOutcome, CurveParameter2, CurvePath2, ExactCurveError, ExactCurveResult,
    UncertaintyReason,
};

/// One path-pair contact with authored curve and span indices.
#[derive(Clone, Debug, PartialEq)]
pub struct CurvePathIntersectionContact2 {
    /// Position of the contributing curve in the first input path.
    first_curve_index: usize,
    /// Position of the contributing curve in the second input path.
    second_curve_index: usize,
    /// Both span locations and their common point, as reported by the curve pair.
    contact: CurveIntersectionContact2,
}

/// One certified shared span between authored curves in two paths.
#[derive(Clone, Debug, PartialEq)]
pub struct CurvePathIntersectionOverlap2 {
    /// Position of the contributing curve in the first input path.
    first_curve_index: usize,
    /// Position of the contributing curve in the second input path.
    second_curve_index: usize,
    /// The two parameter ranges, their correspondence, endpoint ownership and relative traversal.
    overlap: CurveIntersectionOverlap2,
}

/// One point-image parameter component between authored curves in two paths.
#[derive(Clone, Debug, PartialEq)]
pub struct CurvePathIntersectionParameterComponent2 {
    /// Position of the contributing curve in the first input path.
    first_curve_index: usize,
    /// Position of the contributing curve in the second input path.
    second_curve_index: usize,
    /// The full parameter sets on both spans that map to one geometric point.
    component: CurveIntersectionParameterComponent2,
}

impl CurvePathIntersectionParameterComponent2 {
    /// Returns the authored curve index in the first path.
    pub const fn first_curve_index(&self) -> usize {
        self.first_curve_index
    }

    /// Returns the authored curve index in the second path.
    pub const fn second_curve_index(&self) -> usize {
        self.second_curve_index
    }

    /// Returns the complete curve-pair parameter component and its point image.
    pub const fn component(&self) -> &CurveIntersectionParameterComponent2 {
        &self.component
    }
}

/// One incomplete authored curve pair in a path-pair result.
#[derive(Clone, Debug, PartialEq)]
pub struct CurvePathIntersectionBlocker2 {
    /// Position of the contributing curve in the first input path.
    first_curve_index: usize,
    /// Position of the contributing curve in the second input path.
    second_curve_index: usize,
    /// The unresolved span indices and the reason their contribution remains incomplete.
    blocker: CurveIntersectionPairBlocker2,
}

/// Evidence for a path pair. An incomplete report retains its span-pair
/// blockers alongside any contacts. Completeness concerns pair coverage.
/// Check the enclosing [`crate::Provisional`] receipt separately when
/// provisional decisions are permitted.
#[derive(Clone, Debug)]
pub struct CurvePathIntersectionResult2 {
    /// Shared pair evidence and broad-phase counts for this observation.
    data: Arc<CurvePathIntersectionResultData>,
}

/// Immutable report assembled from every candidate before returning to the caller.
#[derive(Debug)]
struct CurvePathIntersectionResultData {
    /// Exact Cartesian product of the authored curve counts before bounds filtering.
    authored_curve_pair_count: usize,
    /// Number of curve pairs that reached preparation after the bounds filter.
    candidate_curve_pair_count: usize,
    /// Point contacts grouped in first-path then second-path curve order.
    contacts: Arc<[CurvePathIntersectionContact2]>,
    /// Positive-length shared images with their curve-pair provenance.
    overlaps: Arc<[CurvePathIntersectionOverlap2]>,
    /// Unresolved span pairs retained alongside any available evidence.
    blockers: Arc<[CurvePathIntersectionBlocker2]>,
    /// Point-image components, with empty storage represented by `None`.
    parameter_components: Option<Arc<[CurvePathIntersectionParameterComponent2]>>,
}

/// Exact pieces of one authored path curve, in traversal order.
#[derive(Clone, Debug)]
pub struct CurvePathSplit2 {
    /// Position of the source curve in its authored path.
    curve_index: usize,
    /// Exact restrictions of that curve in traversal order.
    curves: Arc<[Curve2]>,
}

/// Complete intersection evidence and the resulting split pieces on both source paths.
#[derive(Clone, Debug)]
pub struct CurvePathIntersectionTopology2 {
    /// Shared complete evidence and both ordered split lists.
    data: Arc<CurvePathIntersectionTopologyData>,
}

/// Evidence and source restrictions published together after both paths split successfully.
#[derive(Debug)]
struct CurvePathIntersectionTopologyData {
    /// Complete evidence whose parameters supplied the cuts.
    result: CurvePathIntersectionResult2,
    /// One split record per authored curve of the first path.
    first: Arc<[CurvePathSplit2]>,
    /// One split record per authored curve of the second path.
    second: Arc<[CurvePathSplit2]>,
}

/// Borrows both input paths while preparing pair evidence for one policy attempt.
#[derive(Debug)]
struct CurvePathIntersectionContext<'a> {
    /// Source of the outer iteration and the first local parameter of each pair.
    first: &'a CurvePath2,
    /// Source of the inner iteration and the second local parameter of each pair.
    second: &'a CurvePath2,
    /// Decision policy used during pair preparation and subsequent splitting.
    policy: CurveContext,
    /// Exact Cartesian product of the authored curve counts before bounds filtering.
    authored_curve_pair_count: usize,
    /// Prepared candidates in row-major source order, including geometrically undecided bounds.
    pairs: Vec<CurvePathPair>,
}

/// Retains both source positions alongside the prepared intersection.
#[derive(Debug)]
struct CurvePathPair {
    /// Position of the contributing curve in the first input path.
    first_curve_index: usize,
    /// Position of the contributing curve in the second input path.
    second_curve_index: usize,
    /// Prepared curve-pair kernel queried when the path report is built.
    context: CurveIntersectionContext,
}

/// Discard only a pair proved separate. An undecided box or comparison
/// leaves the pair for exact intersection. Preserve invalid inputs and
/// resource refusals even when the other box is unavailable.
fn curve_pair_bounds_decided_disjoint(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<bool> {
    let (Some(first_bounds), Some(second_bounds)) = (
        optional_exact_proof(first.bounds())?,
        optional_exact_proof(second.bounds())?,
    ) else {
        return Ok(false);
    };
    let overlap = optional_exact_proof(pair_decision(
        first,
        second,
        first_bounds.overlaps_with_policy(second_bounds, policy),
    ))?;
    Ok(overlap == Some(false))
}

impl CurvePath2 {
    /// Computes exact contacts, overlaps, point-image components, and blockers against another path
    /// immediately and reports any consumed terminal decision once. A Cartesian curve count
    /// exceeding `usize` or a refused candidate or evidence vector reservation yields a
    /// path-level `StorageUnavailable` blocker. With multiple curve pairs,
    /// an undecided bound keeps its pair for intersection. A reported
    /// storage or work refusal during filtering stops the entire query
    /// and preserves the failing operation and known curve families.
    pub fn intersect_path(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<CurvePathIntersectionResult2> {
        self.intersect_path_with_policy(other, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::intersect_path`] under an explicit predicate policy.
    pub(crate) fn intersect_path_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurvePathIntersectionResult2>> {
        resolve_certified_operation(policy, |attempt| self.intersect_path_raw(other, attempt))
    }

    /// Prepare candidates and collect their evidence under the active operation attempt.
    pub(crate) fn intersect_path_raw(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePathIntersectionResult2> {
        CurvePathIntersectionContext::try_new(self, other, policy)?.build_evidence()
    }

    /// Computes exact split topology against another path immediately and
    /// reports any consumed terminal decision once. Requires complete
    /// [intersection evidence](Self::intersect_path). Refused storage for
    /// grouping cuts or ordering split records returns an arrangement
    /// blocker before either path's pieces are published.
    pub fn intersection_topology(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<CurvePathIntersectionTopology2> {
        self.intersection_topology_with_policy(other, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::intersection_topology`] under an explicit predicate policy.
    pub(crate) fn intersection_topology_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurvePathIntersectionTopology2>> {
        resolve_certified_operation(policy, |attempt| {
            self.intersection_topology_raw(other, attempt)
        })
    }

    /// Prepare the path pair, require complete evidence and split both sources under this attempt.
    pub(crate) fn intersection_topology_raw(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePathIntersectionTopology2> {
        CurvePathIntersectionContext::try_new(self, other, policy)?.build_topology()
    }
}

/// Attribute an unavailable path-wide table or evidence buffer to the intersection operation.
fn path_storage_error() -> ExactCurveError {
    ExactCurveError::blocked_unattributed(
        CurveOperation2::Intersection,
        UncertaintyReason::StorageUnavailable,
    )
}

/// Grow a candidate or evidence vector before building its next entries. A refused growth
/// leaves previously collected entries intact until the enclosing attempt returns its error.
fn reserve_path_entries<T>(entries: &mut Vec<T>, additional: usize) -> ExactCurveResult<()> {
    entries
        .try_reserve(additional)
        .map_err(|_| path_storage_error())
}

/// Count authored pairs and reserve an initial candidate table before the bounds pass.
fn path_pair_table(counts: [usize; 2]) -> ExactCurveResult<(usize, Vec<CurvePathPair>)> {
    let count = counts[0]
        .checked_mul(counts[1])
        .ok_or_else(path_storage_error)?;
    let capacity = counts[0].saturating_add(counts[1]).min(count);
    let mut pairs = Vec::new();
    pairs
        .try_reserve_exact(capacity)
        .map_err(|_| path_storage_error())?;
    Ok((count, pairs))
}

/// A path-wide product or candidate layout can exceed the target address space.
/// The failure precedes inspection of any particular support pair.
#[cfg(test)]
#[test]
fn path_pair_storage_rejects_count_overflow_and_unaddressable_layout() {
    for counts in [[usize::MAX, 2], [usize::MAX, 1]] {
        assert!(
            matches!(path_pair_table(counts), Err(ExactCurveError::Blocked(b))
            if b.operation() == CurveOperation2::Intersection && b.family().is_none()
            && b.counterpart_family().is_none() && b.reason() == UncertaintyReason::StorageUnavailable)
        );
    }
    let (count, table) = path_pair_table([usize::MAX, 0]).unwrap();
    assert_eq!(count, 0);
    assert_eq!(table.capacity(), 0);
    let (count, table) = path_pair_table([4, 5]).unwrap();
    assert_eq!(count, 20);
    assert!(table.capacity() >= 9);
    let mut collected = vec![4_u32];
    assert_eq!(
        reserve_path_entries(&mut collected, usize::MAX),
        Err(path_storage_error())
    );
    assert_eq!(collected, [4]);
    reserve_path_entries(&mut collected, 1).unwrap();
    collected.push(5);
    assert_eq!(collected, [4, 5]);
}

impl<'a> CurvePathIntersectionContext<'a> {
    /// Visit curve pairs in authored order. A single pair bypasses the bounds filter.
    /// Any preparation error ends the attempt before a path report is available.
    fn try_new(
        first_path: &'a CurvePath2,
        second_path: &'a CurvePath2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let (authored_curve_pair_count, mut pairs) =
            path_pair_table([first_path.curves().len(), second_path.curves().len()])?;
        for (first_curve_index, first) in first_path.curves().iter().enumerate() {
            for (second_curve_index, second) in second_path.curves().iter().enumerate() {
                if authored_curve_pair_count > 1
                    && curve_pair_bounds_decided_disjoint(first, second, policy)?
                {
                    continue;
                }
                reserve_path_entries(&mut pairs, 1)?;
                pairs.push(CurvePathPair {
                    first_curve_index,
                    second_curve_index,
                    context: CurveIntersectionContext::try_new(first, second, policy)?,
                });
            }
        }
        Ok(Self {
            first: first_path,
            second: second_path,
            policy: *policy,
            authored_curve_pair_count,
            pairs,
        })
    }

    /// Attach source indices to each pair report. A failed replay propagates its error, while a
    /// returned span blocker remains available to callers inspecting incomplete evidence.
    /// Check work at publication even when the bounds filter removed all pairs.
    fn build_evidence(&self) -> ExactCurveResult<CurvePathIntersectionResult2> {
        let pair_count = self.pairs.len();
        let mut contacts = Vec::new();
        let mut overlaps = Vec::new();
        let mut blockers = Vec::new();
        let mut parameter_components = Vec::new();
        for pair in &self.pairs {
            let result = pair.context.result_view()?;
            reserve_path_entries(&mut contacts, result.contacts().len())?;
            reserve_path_entries(&mut overlaps, result.overlaps().len())?;
            reserve_path_entries(
                &mut parameter_components,
                result.parameter_components().len(),
            )?;
            reserve_path_entries(&mut blockers, result.blockers().len())?;
            contacts.extend(result.contacts().iter().cloned().map(|contact| {
                CurvePathIntersectionContact2 {
                    first_curve_index: pair.first_curve_index,
                    second_curve_index: pair.second_curve_index,
                    contact,
                }
            }));
            overlaps.extend(result.overlaps().iter().cloned().map(|overlap| {
                CurvePathIntersectionOverlap2 {
                    first_curve_index: pair.first_curve_index,
                    second_curve_index: pair.second_curve_index,
                    overlap,
                }
            }));
            parameter_components.extend(result.parameter_components().iter().cloned().map(
                |component| CurvePathIntersectionParameterComponent2 {
                    first_curve_index: pair.first_curve_index,
                    second_curve_index: pair.second_curve_index,
                    component,
                },
            ));
            blockers.extend(result.blockers().iter().cloned().map(|blocker| {
                CurvePathIntersectionBlocker2 {
                    first_curve_index: pair.first_curve_index,
                    second_curve_index: pair.second_curve_index,
                    blocker,
                }
            }));
        }
        let result = CurvePathIntersectionResult2 {
            data: Arc::new(CurvePathIntersectionResultData {
                authored_curve_pair_count: self.authored_curve_pair_count,
                candidate_curve_pair_count: pair_count,
                contacts: contacts.into(),
                overlaps: overlaps.into(),
                blockers: blockers.into(),
                parameter_components: (!parameter_components.is_empty())
                    .then(|| parameter_components.into()),
            }),
        };
        ExactCurveError::decided(
            CurveOperation2::Intersection,
            crate::policy::decided_after_work(result),
        )
    }

    /// Stop at the first reported blocker. Otherwise use the contacts, overlap ends and
    /// point-image component boundaries to split each path in its own charts.
    /// Recheck work after both split lists have been materialized.
    fn build_topology(&self) -> ExactCurveResult<CurvePathIntersectionTopology2> {
        let result = self.build_evidence()?;
        if let Some(blocker) = result.blockers().first() {
            let reason = blocker.blocker().kind().uncertainty_reason();
            return Err(ExactCurveError::blocked(
                CurveOperation2::Arrangement,
                self.first.curves()[blocker.first_curve_index].family(),
                reason,
            ));
        }
        let first = split_path(
            self.first,
            result
                .contacts()
                .iter()
                .map(|contact| {
                    (
                        contact.first_curve_index(),
                        contact.contact().first().span_index(),
                        contact.contact().first().local_parameter().clone(),
                    )
                })
                .chain(result.overlaps().iter().flat_map(|overlap| {
                    [
                        (
                            overlap.first_curve_index(),
                            overlap.overlap().first_span_index(),
                            overlap.overlap().first_range().start().clone(),
                        ),
                        (
                            overlap.first_curve_index(),
                            overlap.overlap().first_span_index(),
                            overlap.overlap().first_range().end().clone(),
                        ),
                    ]
                }))
                .chain(result.parameter_components().iter().flat_map(|component| {
                    component
                        .component()
                        .first_parameters()
                        .boundaries()
                        .map(|parameter| {
                            (
                                component.first_curve_index(),
                                component.component().first_span_index(),
                                parameter.clone(),
                            )
                        })
                })),
            &self.policy,
        )?;
        let second = split_path(
            self.second,
            result
                .contacts()
                .iter()
                .map(|contact| {
                    (
                        contact.second_curve_index(),
                        contact.contact().second().span_index(),
                        contact.contact().second().local_parameter().clone(),
                    )
                })
                .chain(result.overlaps().iter().flat_map(|overlap| {
                    [
                        (
                            overlap.second_curve_index(),
                            overlap.overlap().second_span_index(),
                            overlap.overlap().second_range().start().clone(),
                        ),
                        (
                            overlap.second_curve_index(),
                            overlap.overlap().second_span_index(),
                            overlap.overlap().second_range().end().clone(),
                        ),
                    ]
                }))
                .chain(result.parameter_components().iter().flat_map(|component| {
                    component
                        .component()
                        .second_parameters()
                        .boundaries()
                        .map(|parameter| {
                            (
                                component.second_curve_index(),
                                component.component().second_span_index(),
                                parameter.clone(),
                            )
                        })
                })),
            &self.policy,
        )?;
        let topology = CurvePathIntersectionTopology2 {
            data: Arc::new(CurvePathIntersectionTopologyData {
                result,
                first: first.into(),
                second: second.into(),
            }),
        };
        ExactCurveError::decided(
            CurveOperation2::Arrangement,
            crate::policy::decided_after_work(topology),
        )
    }
}

impl CurvePathIntersectionContact2 {
    /// Returns the authored curve index in the first path.
    pub const fn first_curve_index(&self) -> usize {
        self.first_curve_index
    }

    /// Returns the authored curve index in the second path.
    pub const fn second_curve_index(&self) -> usize {
        self.second_curve_index
    }

    /// Returns the exact curve-pair contact.
    pub const fn contact(&self) -> &CurveIntersectionContact2 {
        &self.contact
    }
}

impl CurvePathIntersectionOverlap2 {
    /// Returns the authored curve index in the first path.
    pub const fn first_curve_index(&self) -> usize {
        self.first_curve_index
    }

    /// Returns the authored curve index in the second path.
    pub const fn second_curve_index(&self) -> usize {
        self.second_curve_index
    }

    /// Returns the certified overlap.
    pub const fn overlap(&self) -> &CurveIntersectionOverlap2 {
        &self.overlap
    }
}

impl CurvePathIntersectionBlocker2 {
    /// Returns the authored curve index in the first path.
    pub const fn first_curve_index(&self) -> usize {
        self.first_curve_index
    }

    /// Returns the authored curve index in the second path.
    pub const fn second_curve_index(&self) -> usize {
        self.second_curve_index
    }

    /// Returns the exact blocked span pair.
    pub const fn blocker(&self) -> &CurveIntersectionPairBlocker2 {
        &self.blocker
    }
}

impl CurvePathIntersectionResult2 {
    /// Returns the exact Cartesian authored curve-pair count before filtering.
    pub fn authored_curve_pair_count(&self) -> usize {
        self.data.authored_curve_pair_count
    }

    /// Returns the curve-pair count kept by certified broad-phase filtering.
    pub fn candidate_curve_pair_count(&self) -> usize {
        self.data.candidate_curve_pair_count
    }

    /// Returns contacts in deterministic authored curve-pair order.
    pub fn contacts(&self) -> &[CurvePathIntersectionContact2] {
        &self.data.contacts
    }

    /// Returns positive-length overlaps resolved under the active policy.
    pub fn overlaps(&self) -> &[CurvePathIntersectionOverlap2] {
        &self.data.overlaps
    }

    /// Returns all promoted span pairs that remain incomplete.
    pub fn blockers(&self) -> &[CurvePathIntersectionBlocker2] {
        &self.data.blockers
    }

    /// Returns complete parameter components with a single point image.
    pub fn parameter_components(&self) -> &[CurvePathIntersectionParameterComponent2] {
        self.data.parameter_components.as_deref().unwrap_or(&[])
    }

    /// Returns true when no span pair has an outstanding blocker after filtering.
    pub fn is_complete(&self) -> bool {
        self.data.blockers.is_empty()
    }

    /// Returns true when complete replay found no shared point or span.
    /// False also covers incomplete reports.
    pub fn is_disjoint(&self) -> bool {
        self.is_complete()
            && self.data.contacts.is_empty()
            && self.data.overlaps.is_empty()
            && self.parameter_components().is_empty()
    }
}

impl CurvePathSplit2 {
    /// Returns the authored path curve index.
    pub const fn curve_index(&self) -> usize {
        self.curve_index
    }

    /// Returns exact curve pieces in source traversal order.
    pub fn curves(&self) -> &[Curve2] {
        &self.curves
    }
}

impl CurvePathIntersectionTopology2 {
    /// Returns the complete result that generated this topology.
    pub fn result(&self) -> &CurvePathIntersectionResult2 {
        &self.data.result
    }

    /// Returns split topology for authored curves in the first path.
    pub fn first(&self) -> &[CurvePathSplit2] {
        &self.data.first
    }

    /// Returns split topology for authored curves in the second path.
    pub fn second(&self) -> &[CurvePathSplit2] {
        &self.data.second
    }
}

/// Group cuts by authored curve and pass its span indices and exact local parameters to the
/// curve splitter. Preserve source order, including the curves with no cuts.
/// Reserve one bucket and one result per curve. Grow each bucket as cuts
/// arrive and stop before splitting if any of these reservations fails.
fn split_path(
    path: &CurvePath2,
    parameters: impl Iterator<Item = (usize, usize, CurveParameter2)>,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<CurvePathSplit2>> {
    let operation = CurveOperation2::Arrangement;
    let count = path.curves().len();
    let mut by_curve = ExactCurveError::decided(operation, crate::storage::workspace(count))?;
    by_curve.resize_with(count, Vec::new);
    for (curve_index, span_index, parameter) in parameters {
        ExactCurveError::decided(
            operation,
            crate::storage::push(&mut by_curve[curve_index], (span_index, parameter)),
        )?;
    }
    let mut splits = ExactCurveError::decided(operation, crate::storage::workspace(count))?;
    for (curve_index, (curve, parameters)) in path.curves().iter().zip(by_curve).enumerate() {
        splits.push(CurvePathSplit2 {
            curve_index,
            curves: split_curve(curve, parameters.into_iter(), policy)?.into(),
        });
    }
    Ok(splits)
}

/// Check broad-phase declines, empty reports and the two path split tables.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::storage::with_refused_workspace;
    use crate::test_support::{after_denial, certified, point, terminally_unresolved_zero};
    use crate::{CurveFamily2, LineSeg2, Point2};

    /// Two consecutive horizontal segments at height three.
    fn upper_path() -> CurvePath2 {
        CurvePath2::try_new(vec![
            LineSeg2::try_new(point(-1, 3), point(1, 3))
                .unwrap()
                .try_into()
                .unwrap(),
            LineSeg2::try_new(point(1, 3), point(2, 3))
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap()
    }

    /// The x ordering of the lower segment's endpoints is unresolved.
    /// Keep both candidates. Their line parameters exclude a shared point.
    #[test]
    fn path_bounds_geometric_decline() {
        let edge = Curve2::try_from(
            LineSeg2::try_new(
                point(0, 0),
                Point2::new(terminally_unresolved_zero(), r!(1)),
            )
            .unwrap(),
        )
        .unwrap();
        assert_eq!(
            edge.bounds().unwrap_err(),
            ExactCurveError::blocked(
                CurveOperation2::NativeTopology,
                CurveFamily2::Line,
                UncertaintyReason::Ordering
            )
        );
        let lower = CurvePath2::try_new(vec![edge]).unwrap();
        let upper = upper_path();
        for (a, b) in [(&lower, &upper), (&upper, &lower)] {
            let result = certified(
                a.intersect_path_with_policy(b, &CurveContext::STRICT)
                    .unwrap(),
            );
            assert_eq!(result.candidate_curve_pair_count(), 2);
            assert!(result.is_disjoint());
        }
    }

    /// The second path ends two units below the first. Its single
    /// edge distinguishes its reservations from the first path's two.
    fn separated_paths() -> (CurvePath2, CurvePath2) {
        let upper = upper_path();
        let lower = CurvePath2::try_new(vec![
            LineSeg2::try_new(point(0, 0), point(0, 1))
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        (upper, lower)
    }

    /// Disjoint boxes eliminate every candidate. A refusal after filtering
    /// or cancellation must still stop publication. Retry the same context.
    #[test]
    fn filtered_path_work_retry() {
        let (upper, lower) = separated_paths();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let context = CurvePathIntersectionContext::try_new(&upper, &lower, &policy).unwrap();
            assert!(context.pairs.is_empty());
            let denied = || {
                for error in [
                    context.build_evidence().unwrap_err(),
                    context.build_topology().unwrap_err(),
                ] {
                    assert_eq!(
                        error,
                        ExactCurveError::blocked_unattributed(
                            CurveOperation2::Intersection,
                            UncertaintyReason::BudgetExhausted
                        )
                    );
                }
            };
            after_denial(denied);
            let token = crate::CancellationToken::new();
            let outcome = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    token.cancel();
                    denied();
                },
            );
            assert_eq!(
                outcome.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            // The two upper lines each need one row. The lower path
            // then reserves its parameter buckets, split list and line row.
            for skip in [0, 1, 4] {
                assert_eq!(
                    with_refused_workspace(1, skip, || context.build_topology()).unwrap_err(),
                    ExactCurveError::blocked(
                        CurveOperation2::Arrangement,
                        CurveFamily2::Line,
                        UncertaintyReason::StorageUnavailable
                    )
                );
            }
            for skip in [2, 3] {
                assert_eq!(
                    with_refused_workspace(1, skip, || context.build_topology()).unwrap_err(),
                    ExactCurveError::blocked_unattributed(
                        CurveOperation2::Arrangement,
                        UncertaintyReason::StorageUnavailable
                    )
                );
            }
            let topology = context.build_topology().unwrap();
            assert!(topology.result().is_disjoint());
            assert_eq!(topology.result().candidate_curve_pair_count(), 0);
            for (pieces, path) in [(topology.first(), &upper), (topology.second(), &lower)] {
                assert_eq!(pieces.len(), path.curves().len());
                for (i, piece) in pieces.iter().enumerate() {
                    assert_eq!(piece.curve_index(), i);
                    assert_eq!(piece.curves(), &path.curves()[i..=i]);
                }
            }
        }
    }

    /// Signal cancellation when the second split list is reserved. There
    /// are no cuts or further pair predicates to observe it. Check both
    /// the inner operation and the enclosing budget before retrying.
    #[test]
    fn path_topology_cancellation_at_publication() {
        let (upper, lower) = separated_paths();
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let token = crate::CancellationToken::new();
            let split = || upper.intersection_topology(&lower);
            let attempt = crate::evaluate_with_cancellable_budget(
                policy,
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result =
                        crate::storage::interrupt_workspace(1, 3, Some(token.clone()), split);
                    assert_eq!(
                        result.unwrap_err(),
                        ExactCurveError::blocked_unattributed(
                            CurveOperation2::Arrangement,
                            UncertaintyReason::BudgetExhausted
                        )
                    );
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            let retry = crate::evaluate_under(policy, split)
                .certified()
                .unwrap()
                .unwrap();
            assert!(retry.result().is_disjoint());
            assert_eq!((retry.first().len(), retry.second().len()), (2, 1));
        }
    }

    /// Refuse the grouping table, a first cut and the ordered split list.
    /// No partial output escapes. A retry splits only the first edge.
    #[test]
    fn path_cut_storage_retry() {
        let path = upper_path();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let split = || {
                split_path(
                    &path,
                    std::iter::once((0, 0, CurveParameter2::from(r!(1 / 2)))),
                    &policy,
                )
            };
            for (slots, skip) in [(2, 0), (1, 0), (2, 1)] {
                assert_eq!(
                    with_refused_workspace(slots, skip, split).unwrap_err(),
                    ExactCurveError::blocked_unattributed(
                        CurveOperation2::Arrangement,
                        UncertaintyReason::StorageUnavailable
                    )
                );
            }
            let parts = split().unwrap();
            assert_eq!(parts.len(), 2);
            let [left, right] = parts[0].curves() else {
                panic!("two halves")
            };
            assert_eq!(left.end().coordinates(), Some(&point(0, 3)));
            assert_eq!(right.start().coordinates(), Some(&point(0, 3)));
            assert_eq!(parts[1].curves(), &path.curves()[1..]);
        }
    }
}
