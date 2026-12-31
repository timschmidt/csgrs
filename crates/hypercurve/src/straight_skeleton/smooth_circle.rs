//! Single-cover recognition for a validated closed chain on one oriented circle.

use super::*;
use crate::CircularArc2;

impl Contour2 {
    /// For a closed contour whose arc incidences have been checked, recognize a
    /// common oriented circle. Return its first arc for a single cover. Report
    /// a repeated or undecidable turn to the consumer that requested the proof.
    pub(super) fn smooth_circle_cover(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<Result<&CircularArc2, StraightSkeletonBlocker2>>> {
        let Some(Segment2::Arc(first)) = self.segments().first() else {
            return Ok(None);
        };
        // Validated adjacent endpoints lie on both circles. Equal centers
        // therefore imply equal radii even when the stored expressions differ.
        for segment in self.segments() {
            require_slots(crate::policy::poll_work())?;
            let Segment2::Arc(arc) = segment else {
                return Ok(None);
            };
            if arc.is_clockwise() != first.is_clockwise()
                || crate::segment::points_equal(arc.center(), first.center(), policy) != Some(true)
            {
                return Ok(None);
            }
        }
        // All carriers were checked above. Revisit this immutable slice
        // directly instead of allocating a parallel row of arc references.
        let arcs = self.segments().iter().map(|segment| match segment {
            Segment2::Arc(arc) => arc,
            Segment2::Line(_) => unreachable!("validated circular chain"),
        });
        Ok(Some(match multiple_turns(arcs, policy)? {
            Some(false) => Ok(first),
            Some(true) => Err(StraightSkeletonBlocker2::SelfContact),
            None => Err(StraightSkeletonBlocker2::UncertainSelfContact),
        }))
    }

    /// Supply a single circular wavefront to local and global event queries.
    /// A repeated circle traversal or a self-contact between the two edges of a
    /// mixed pair is invalid. An unresolved comparison leaves the query undecided.
    pub(super) fn smooth_circle_for_event_query(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<&CircularArc2>>> {
        match self.smooth_circle_cover(policy)? {
            None => {
                if let [first, second] = self.segments()
                    && decided!(
                        crate::self_intersect::validated_closed_pair_has_self_contact(
                            first, second, policy
                        )?,
                        Ok
                    )
                {
                    return Err(crate::CurveError::Topology(
                        "a two-edge wavefront has a self-contact".into(),
                    ));
                }
                Ok(Classification::Decided(None))
            }
            Some(Ok(circle)) => Ok(Classification::Decided(Some(circle))),
            Some(Err(StraightSkeletonBlocker2::SelfContact)) => Err(crate::CurveError::Topology(
                "a circular skeleton wavefront traverses its support more than once".into(),
            )),
            Some(Err(_)) => Ok(Classification::Uncertain(
                crate::UncertaintyReason::Predicate,
            )),
        }
    }

    /// Build the branch-free graph for a smooth single cover. A repeated or
    /// undecided cover retains its input-validation blocker.
    pub(super) fn co_circular_shape_preserving_skeleton(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<StraightSkeletonResult2>> {
        let first = match self.smooth_circle_cover(policy)? {
            Some(Ok(first)) => first,
            Some(Err(blocker)) => {
                return Ok(Some(blocked_shape_preserving_evidence(
                    self.segments().len(),
                    StraightSkeletonStage2::InputValidation,
                    blocker,
                )));
            }
            None => return Ok(None),
        };
        let radius = first.radius_squared().sqrt()?;
        Ok(Some(StraightSkeletonResult2 {
            stage: StraightSkeletonStage2::Complete,
            source_edge_count: self.segments().len(),
            event_count: 1,
            simultaneous_event_count: usize::from(self.segments().len() > 1),
            split_event_count: 0,
            vertex_event_count: 0,
            skeleton: Some(StraightSkeleton2 {
                nodes: Vec::new(),
                arcs: Vec::new(),
                source_edge_count: self.segments().len(),
                maximum_time: radius,
            }),
            blocker: None,
        }))
    }
}

/// Every arc queried here is incident to the probe's circle. Test its closed
/// angular sweep. One proved hit settles membership in the union even if
/// another arc's half-plane comparison is undecided.
fn any_sweep_contains<'a>(
    arcs: impl Iterator<Item = &'a CircularArc2>,
    point: &Point2,
    policy: &CurveContext,
) -> Option<bool> {
    let mut hit = Some(false);
    for arc in arcs {
        match arc.contains_sweep_point_with_policy(point, policy) {
            Classification::Decided(true) => return Some(true),
            Classification::Decided(false) => {}
            Classification::Uncertain(_) => hit = None,
        }
    }
    hit
}

/// A closed codirected chain makes a positive integer number of turns. It
/// makes more than one exactly when it visits its starting point between
/// departure and final return. Neither the first nor last arc can pass that
/// point in its open interior. With two arcs the only possible intermediate
/// visit is their common junction. With more arcs all intermediate visits
/// belong to the closed sweeps between the first and last arcs.
fn multiple_turns<'a>(
    arcs: impl ExactSizeIterator<Item = &'a CircularArc2> + Clone,
    policy: &CurveContext,
) -> CurveResult<Option<bool>> {
    let first = arcs
        .clone()
        .next()
        .expect("validated nonempty circular chain");
    let hit = match arcs.len() {
        1 => Some(false),
        2 => crate::segment::points_equal(first.start(), first.end(), policy),
        count => any_sweep_contains(arcs.clone().skip(1).take(count - 2), first.start(), policy),
    };
    if hit.is_some() {
        return Ok(hit);
    }

    // An interior point of any one arc belongs to another arc exactly when
    // there are multiple turns. This independent witness can decide a cover
    // when a junction comparison is unavailable.
    for (index, arc) in arcs.clone().enumerate() {
        require_slots(crate::policy::poll_work())?;
        if let Classification::Decided(point) = arc.representative_point_with_policy(policy)? {
            let others = arcs.clone().take(index).chain(arcs.clone().skip(index + 1));
            if let Some(hit) = any_sweep_contains(others, &point, policy) {
                return Ok(Some(hit));
            }
        }
    }
    Ok(None)
}

/// Strict cover classification when a junction may coincide with the start of the ring.
#[cfg(test)]
mod tests {
    use super::*;

    /// An unresolved equality leaves a two-piece cover undecided. A later definite return
    /// certifies overlap even when an earlier arc's membership test is inconclusive.
    #[test]
    fn ambiguous_junction_preserves_uncertainty_until_a_return_is_proved() {
        let a = Point2::from_values(1, 0);
        let theta = crate::test_support::terminally_unresolved_zero();
        let b = Point2::new(theta.clone().cos(), theta.sin());
        let arc = |start, end| {
            // Both endpoints are exact unit-circle points by their defining parametrization.
            CircularArc2::new_with_certified_radius(
                start,
                end,
                Point2::from_values(0, 0),
                Real::one(),
                false,
                None,
            )
            .unwrap()
        };
        let ab = arc(a.clone(), b.clone());
        let ba = arc(b.clone(), a.clone());
        let policy = &CurveContext::STRICT;
        assert_eq!(crate::segment::points_equal(&a, &b, policy), None);
        assert_eq!(
            multiple_turns([&ab, &ba].into_iter(), policy).unwrap(),
            None
        );
        let c = Point2::from_values(0, 1);
        let uncertain = arc(b.clone(), c.clone());
        let ca = arc(c, a.clone());
        let full = arc(a.clone(), a.clone());
        assert_eq!(
            any_sweep_contains([&uncertain].into_iter(), &a, policy),
            None
        );
        assert_eq!(
            multiple_turns([&ab, &uncertain, &ca, &full].into_iter(), policy).unwrap(),
            Some(true)
        );
    }
}
