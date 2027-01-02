//! Unordered native-edge input assembly for [`crate::CurveRegion2`].
//!
//! The adapter checks pairwise endpoint incidence and orders each closed walk
//! under the supplied context. It retains each source segment or its reversal.
//! The `CurveRegion2` unary arrangement handles interior intersections, overlaps,
//! winding, face selection, and material and hole roles.

use crate::{
    Classification, CurveContext, CurveFamily2, CurveOperation2, ExactCurveError, ExactCurveResult,
    Point2, Segment2, UncertaintyReason, storage,
};

/// Orders an unordered native edge soup into closed walks.
///
/// Every endpoint must have exactly one other incident endpoint. This is the
/// only topology imposed by the input adapter: intersections away from source
/// endpoints deliberately remain in the curves for the general arrangement
/// kernel to split and regularize. A one-edge full circle is valid because its
/// start and end incidences match one another. A refused walk buffer or
/// reversed arc owner blocks construction without publishing any ring.
/// Check work before validating endpoints and before returning the walks,
/// including the empty list. Errors name the arc family for mixed input.
pub(crate) fn assemble_unordered_segment_rings(
    segments: &[Segment2],
    policy: &CurveContext,
) -> ExactCurveResult<Vec<Vec<Segment2>>> {
    let family = if segments.iter().any(|s| matches!(s, Segment2::Arc(_))) {
        CurveFamily2::CircularArc
    } else {
        CurveFamily2::Line
    };
    let operation = CurveOperation2::Construction;
    let blocked = |reason| ExactCurveError::blocked(operation, family, reason);
    let error = |cause| ExactCurveError::invalid(operation, family, cause);
    storage::proof_slots(crate::policy::poll_work()).map_err(blocked)?;
    validate_endpoint_degree_two(segments, policy).map_err(blocked)?;

    let mut used =
        ExactCurveError::decided_for(operation, family, storage::defaults::<bool>(segments.len()))?;
    let mut rings = Vec::new();
    while let Some(seed_index) = used.iter().position(|used| !*used) {
        let mut current = segments[seed_index].clone();
        let ring_start = current.start().clone();
        let mut ring = Vec::new();
        ExactCurveError::decided_for(operation, family, storage::push(&mut ring, current.clone()))?;
        used[seed_index] = true;

        loop {
            match exact_points_match(current.end(), &ring_start, policy) {
                Classification::Decided(true) => break,
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Err(blocked(reason)),
            }

            let next = match unique_unused_incident_segment(current.end(), segments, &used, policy)
            {
                Classification::Decided(Some(next)) => next,
                Classification::Decided(None) => return Err(blocked(UncertaintyReason::Boundary)),
                Classification::Uncertain(reason) => return Err(blocked(reason)),
            };
            used[next.segment_index] = true;
            current = if next.reversed {
                segments[next.segment_index].reversed().map_err(error)?
            } else {
                segments[next.segment_index].clone()
            };
            ExactCurveError::decided_for(
                operation,
                family,
                storage::push(&mut ring, current.clone()),
            )?;
        }

        ExactCurveError::decided_for(operation, family, storage::push(&mut rings, ring))?;
    }
    ExactCurveError::decided_for(operation, family, crate::policy::decided_after_work(rings))
}

/// Compare all endpoint occurrences under the active policy. Each occurrence
/// needs exactly one partner, including the opposite end of a full circle.
/// An open or branching vertex reports `Boundary`. Work is quadratic in
/// the number of segments, in addition to scalar predicate costs.
/// Reserve two borrowed points per segment before comparing them.
/// A slot count overflow or refusal reports `StorageUnavailable`.
fn validate_endpoint_degree_two(
    segments: &[Segment2],
    policy: &CurveContext,
) -> Result<(), UncertaintyReason> {
    let count = segments
        .len()
        .checked_mul(2)
        .ok_or(UncertaintyReason::StorageUnavailable)?;
    let mut endpoints = storage::proof_slots(storage::workspace(count))?;
    for segment in segments {
        endpoints.push(segment.start());
        endpoints.push(segment.end());
    }
    for (endpoint_index, endpoint) in endpoints.iter().enumerate() {
        let mut match_count = 0_usize;
        for (candidate_index, candidate) in endpoints.iter().enumerate() {
            if endpoint_index == candidate_index {
                continue;
            }
            match exact_points_match(endpoint, candidate, policy) {
                Classification::Decided(true) => match_count += 1,
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Err(reason),
            }
        }
        if match_count != 1 {
            return Err(UncertaintyReason::Boundary);
        }
    }
    Ok(())
}

/// Unvisited edge selected to continue a walk from its current endpoint.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct NextSegment {
    /// Position in the original input slice.
    segment_index: usize,
    /// The matching endpoint is the source end, so traversal must reverse.
    reversed: bool,
}

/// Locate the unused incident edge and its traversal direction. No match is
/// returned as `None`, a second match as `Boundary`, and a declined scalar
/// comparison propagates its uncertainty.
fn unique_unused_incident_segment(
    target: &Point2,
    segments: &[Segment2],
    used: &[bool],
    policy: &CurveContext,
) -> Classification<Option<NextSegment>> {
    let mut selected = None;
    for (segment_index, segment) in segments.iter().enumerate() {
        if used[segment_index] {
            continue;
        }
        for (point, reversed) in [(segment.start(), false), (segment.end(), true)] {
            match exact_points_match(target, point, policy) {
                Classification::Decided(true) => {
                    if selected.is_some() {
                        return Classification::Uncertain(UncertaintyReason::Boundary);
                    }
                    selected = Some(NextSegment {
                        segment_index,
                        reversed,
                    });
                }
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
        }
    }
    Classification::Decided(selected)
}

/// Decide whether squared Cartesian distance is zero under this context.
/// A terminal decision contributes to the enclosing operation's certainty.
/// Check work even on structural zeros so a cancelled comparison cannot
/// authorize a walk or become a boundary diagnostic.
fn exact_points_match(
    left: &Point2,
    right: &Point2,
    policy: &CurveContext,
) -> Classification<bool> {
    let same = crate::classify::is_zero(&left.distance_squared(right), policy);
    decided!(crate::policy::poll_work());
    same.map_or(
        Classification::Uncertain(UncertaintyReason::RealSign),
        Classification::Decided,
    )
}

#[cfg(test)]
/// Check retained source evidence after the ring handoff and a subsequent operation.
mod tests {
    use super::*;
    use crate::{CircularArc2, LineSeg2, segment::RetainedLineRelation2};
    use hyperreal::Real;

    /// With two outgoing edges at the same junction the second must
    /// reverse. Refused reversal and ring buffers must all be retryable.
    #[test]
    fn reversed_ring_owner_retry() {
        let p = Point2::from_values;
        let segments = [
            Segment2::Line(LineSeg2::try_new(p(-1, 0), p(1, 0)).unwrap()),
            Segment2::Arc(CircularArc2::try_from_center(p(-1, 0), p(1, 0), p(0, 0), true).unwrap()),
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let run = || assemble_unordered_segment_rings(&segments, &policy);
            for result in [
                storage::refuse_workspace_for::<bool, _>(2, run),
                storage::interrupt_growth::<Segment2, _>(0, None, run),
                storage::interrupt_growth::<Vec<Segment2>, _>(0, None, run),
                storage::interrupt_owner::<crate::segment::CircularArcRetainedFacts2, _>(
                    0, None, run,
                ),
            ] {
                assert!(matches!(result,Err(ExactCurveError::Blocked(b))
                    if b.operation()==CurveOperation2::Construction && b.family()==Some(CurveFamily2::CircularArc)
                    && b.reason()==UncertaintyReason::StorageUnavailable));
            }
            #[cfg(feature = "dispatch-trace")]
            let ring = {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                let result = trace::with_recording(run);
                // Twelve ordered endpoint comparisons, three checks of the
                // first junction and one check that the reversed arc closes.
                assert_eq!(
                    trace::take_trace().path_count(
                        "real",
                        "product_sum",
                        "exact-rational-known-shared-denom",
                    ),
                    16
                );
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let ring = run();
            assert_eq!(
                ring.unwrap(),
                [vec![segments[0].clone(), segments[1].reversed().unwrap()]]
            );
        }
    }

    /// Both input orders of a chord and semicircle retain the signed CAD bulge and
    /// the offset chord's source displacement when a second offset consumes it.
    #[test]
    fn unordered_ring_keeps_bulge_and_line_offset_evidence() {
        let p = Point2::from_values;
        let source = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
        let line = source.offset_left(Real::one()).unwrap();
        let arc = CircularArc2::from_bulge(p(4, 1), p(0, 1), Real::one()).unwrap();
        let expected = source.offset_left(Real::from(2)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for segments in [
                [Segment2::Line(line.clone()), Segment2::Arc(arc.clone())],
                [Segment2::Arc(arc.clone()), Segment2::Line(line.clone())],
            ] {
                let rings = assemble_unordered_segment_rings(&segments, &policy).unwrap();
                assert_eq!(rings.len(), 1);
                assert_eq!(rings[0].len(), 2);
                for segment in &rings[0] {
                    match segment {
                        Segment2::Arc(arc) => {
                            assert_eq!(
                                arc.bulge().map(|view| view.value().into_owned()),
                                Some(Real::one())
                            );
                            assert!(arc.endpoints_on_stored_circle_are_certified());
                        }
                        Segment2::Line(chord) => {
                            let next = chord.offset_left(Real::one()).unwrap();
                            assert_eq!(
                                next.retained_offset_relation(&expected, &policy),
                                Some(RetainedLineRelation2::Coincident)
                            );
                        }
                    }
                }
                let region = crate::CurveRegion2::arrange_unordered_segments_with_policy(
                    &segments,
                    crate::FillRule::NonZero,
                    &policy,
                )
                .unwrap();
                assert_eq!(region.certainty, crate::CurveCertainty::Certified);
                for (point, expected) in [
                    (p(2, 2), crate::RegionPointLocation::Inside),
                    (p(2, 1), crate::RegionPointLocation::Boundary),
                    (p(2, 0), crate::RegionPointLocation::Outside),
                ] {
                    assert_eq!(
                        region
                            .value
                            .classify_point_with_policy(&point.into(), &policy)
                            .unwrap()
                            .into_value(),
                        Classification::Decided(expected)
                    );
                }
            }
        }
    }

    /// The four endpoint occurrences belong to one chord and one semicircle.
    /// A refused degree table blocks both the adapter and the public operation.
    #[test]
    fn endpoint_table_refusal_reaches_construction() {
        let p = Point2::from_values;
        let segments = [
            Segment2::Line(LineSeg2::try_new(p(-1, 0), p(1, 0)).unwrap()),
            Segment2::Arc(
                CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap(),
            ),
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let assemble = || assemble_unordered_segment_rings(&segments, &policy);
            let arrange = || {
                crate::CurveRegion2::arrange_unordered_segments_with_policy(
                    &segments,
                    crate::FillRule::NonZero,
                    &policy,
                )
            };
            let error = ExactCurveError::blocked(
                CurveOperation2::Construction,
                CurveFamily2::CircularArc,
                UncertaintyReason::StorageUnavailable,
            );
            assert_eq!(
                storage::refuse_workspace_for::<&Point2, _>(4, assemble).unwrap_err(),
                error
            );
            assert_eq!(
                storage::refuse_workspace_for::<&Point2, _>(4, arrange).unwrap_err(),
                error
            );
            assert_eq!(assemble().unwrap(), [segments.to_vec()]);
            let region = crate::test_support::certified(arrange().unwrap());
            assert_eq!(region.len(), 1);
            assert!(
                crate::test_support::certified(
                    region
                        .boolean_region_with_policy(&region, crate::BooleanOp::Xor, &policy)
                        .unwrap()
                )
                .is_empty()
            );
        }
    }

    /// Denial precedes empty success and an open endpoint diagnostic.
    /// Cancellation while appending the completed ring leaves no output.
    #[test]
    fn ring_assembly_stops_before_publication() {
        let p = Point2::from_values;
        let triangle = [(0, 0, 2, 0), (0, 0, 0, 2), (2, 0, 0, 2)]
            .map(|(x, y, u, v)| Segment2::Line(LineSeg2::try_new(p(x, y), p(u, v)).unwrap()));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = |n: usize| assemble_unordered_segment_rings(&triangle[..n], &policy);
            let denied = ExactCurveError::blocked(
                CurveOperation2::Construction,
                CurveFamily2::Line,
                UncertaintyReason::BudgetExhausted,
            );
            crate::test_support::after_denial(|| {
                for n in [0, 1, 3] {
                    assert_eq!(query(n).unwrap_err(), denied);
                }
            });
            for last in [false, true] {
                let token = crate::CancellationToken::new();
                let attempt = crate::evaluate_with_cancellable_budget(
                    policy.predicate_policy(),
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        let result = if last {
                            storage::interrupt_growth::<Vec<Segment2>, _>(
                                0,
                                Some(token.clone()),
                                || query(3),
                            )
                        } else {
                            // Even structural zero and nonzero comparisons must
                            // preserve a cancellation before reporting an open end.
                            storage::interrupt_workspace_for::<&Point2, _>(
                                2,
                                0,
                                Some(token.clone()),
                                || query(1),
                            )
                        };
                        assert_eq!(result.unwrap_err(), denied);
                    },
                );
                assert_eq!(
                    attempt.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
            }
            assert!(query(0).unwrap().is_empty());
            assert_eq!(
                query(1).unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::Construction,
                    CurveFamily2::Line,
                    UncertaintyReason::Boundary
                )
            );
            assert_eq!(
                query(3).unwrap(),
                [vec![
                    triangle[0].clone(),
                    triangle[2].clone(),
                    triangle[1].reversed().unwrap()
                ]]
            );
        }
    }
}
