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
    Ok(rings)
}

/// Compare all endpoint occurrences under the active policy. Each occurrence
/// needs exactly one partner, including the opposite end of a full circle.
/// An open or branching vertex reports `Boundary`. Work is quadratic in
/// the number of segments, in addition to scalar predicate costs.
fn validate_endpoint_degree_two(
    segments: &[Segment2],
    policy: &CurveContext,
) -> Result<(), UncertaintyReason> {
    let endpoints = segments
        .iter()
        .flat_map(|segment| [segment.start(), segment.end()])
        .collect::<Vec<_>>();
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
fn exact_points_match(
    left: &Point2,
    right: &Point2,
    policy: &CurveContext,
) -> Classification<bool> {
    match crate::classify::is_zero(&left.distance_squared(right), policy) {
        Some(value) => Classification::Decided(value),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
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
            assert_eq!(
                run().unwrap(),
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
}
