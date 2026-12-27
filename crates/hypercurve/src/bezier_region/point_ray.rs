//! Classify retained points by signed crossings of lines and minor arcs.
//!
//! A missing loop, fragment or incidence buffer blocks the whole query.
//! Only geometric uncertainty permits a new direction or a probe fallback.

use super::*;
use crate::bezier_offset::{BezierAlgebraicChord2, algebraic_chord_points_linear_order};
use crate::policy::{classification_after_work, decided_after_work};
use crate::storage::workspace;
use std::cmp::Ordering;

/// Reserve one evaluator per fragment, then prepare selected circular
/// arcs and chords in traversal order. Keep the policy of retained chords.
/// A failed line conversion or unavailable endpoint stops preparation.
fn prepare_point_ray_fragments(
    boundary: &CurveRegionBoundaryLoop2,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<AlgebraicRayRetainedFragment2>>> {
    decided!(decided_after_work(()), Ok);
    let mut result = decided!(workspace(boundary.fragments().len()), Ok);
    for fragment in boundary.fragments() {
        if let BezierSplitFragment2::AlgebraicCuspSemicircle(circle) = fragment {
            match circle.algebraic_ray_evaluator(policy)? {
                Classification::Decided(ray) => {
                    result.push(AlgebraicRayRetainedFragment2::AlgebraicCusp(ray))
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            continue;
        }
        let chord = match fragment {
            BezierSplitFragment2::AlgebraicChord(chord) => chord.clone(),
            _ => {
                let line = decided!(retained_line_fragment_segment(fragment, policy)?, Ok);
                decided!(
                    BezierAlgebraicChord2::try_new(
                        line.start().clone().into(),
                        line.end().clone().into(),
                        policy,
                    )?,
                    Ok
                )
            }
        };
        chord.validate_policy(policy)?;
        result.push(AlgebraicRayRetainedFragment2::AlgebraicChord(chord));
    }
    Ok(decided_after_work(result))
}

/// Test incidence before counting crossings with strict predicates.
/// Ordinary membership returns boundary on the first proved contact.
/// A side ray records all incident pieces, omits their origin contacts
/// and rejects directions collinear with an endpoint. Only the source loop
/// supplies a fragment index. Its designated piece must contain the origin.
fn prepared_point_ray_winding(
    fragments: &[AlgebraicRayRetainedFragment2],
    point: &CurvePoint2,
    direction_x: &Real,
    direction_y: &Real,
    skip_incident_origin: bool,
    source: Option<usize>,
    policy: &CurveContext,
) -> CurveResult<Classification<RetainedRayWinding>> {
    // A direction can be discarded for an endpoint contact or an undecided
    // predicate. Do not consume an approximate terminal before another ray
    // (or the existing probe) has a chance to establish an exact answer.
    // Keep the caller's replay policy for qualified source dependencies.
    policy.strict_predicate_pass(|| {
        let mut incident = decided!(workspace(fragments.len()), Ok);
        for (index, fragment) in fragments.iter().enumerate() {
            let contains = match fragment {
                AlgebraicRayRetainedFragment2::AlgebraicCusp(circle) => {
                    circle.contains_point_for_point(point, policy)?
                }
                AlgebraicRayRetainedFragment2::AlgebraicChord(chord) => {
                    chord.contains_point(point, policy)?
                }
                _ => return Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
            };
            match contains {
                Classification::Decided(true) if !skip_incident_origin => {
                    return Ok(Classification::Decided(RetainedRayWinding::Boundary));
                }
                Classification::Decided(false) if source == Some(index) => {
                    return Err(CurveError::Topology(
                        "the side-ray origin is outside its source fragment".into(),
                    ));
                }
                Classification::Decided(contains) => incident.push(contains),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let side_x = -direction_y;
        let side_y = direction_x;
        let mut winding = 0_i32;
        for (fragment, incident) in fragments.iter().zip(incident) {
            let delta = match fragment {
                AlgebraicRayRetainedFragment2::AlgebraicCusp(circle) => {
                    let sides = decided!(
                        circle.endpoint_side_signs_for_point(point, &side_x, side_y, policy)?,
                        Ok
                    );
                    if sides.contains(&RealSign::Zero) {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    if incident {
                        match circle.forward_ray_winding_delta_skipping_incident_origin_for_point(
                            point,
                            direction_x,
                            direction_y,
                            policy,
                        )? {
                            Classification::Decided(Some(delta)) => Classification::Decided(delta),
                            Classification::Decided(None) => {
                                return Err(CurveError::Topology(
                                    "a retained arc lost its certified ray-origin incidence".into(),
                                ));
                            }
                            Classification::Uncertain(reason) => Classification::Uncertain(reason),
                        }
                    } else {
                        circle.forward_ray_winding_delta_for_point(
                            point,
                            direction_x,
                            direction_y,
                            false,
                            policy,
                        )?
                    }
                }
                AlgebraicRayRetainedFragment2::AlgebraicChord(chord) => {
                    let mut sides = [Ordering::Equal; 2];
                    for (side, endpoint) in sides.iter_mut().zip([chord.start(), chord.end()]) {
                        *side = decided!(
                            algebraic_chord_points_linear_order(
                                endpoint, point, &side_x, side_y, policy,
                            )?,
                            Ok
                        );
                    }
                    if sides.contains(&Ordering::Equal) {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    if incident || sides[0] == sides[1] {
                        Classification::Decided(0)
                    } else {
                        let side = decided!(chord.oriented_support_side(point, policy)?, Ok);
                        Classification::Decided(crate::contour::line_winding_decision(
                            sides[0] != Ordering::Greater,
                            sides[1] == Ordering::Greater,
                            side,
                        ))
                    }
                }
                _ => return Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
            };
            match delta {
                Classification::Decided(delta) => winding = add_ray_winding(winding, delta)?,
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        Ok(Classification::Decided(RetainedRayWinding::Winding(
            winding,
        )))
    })
}

/// Detect boundary incidence or return the signed winding of one loop.
/// Away from the boundary each endpoint excludes at most one integer
/// slope, so try at most twice the fragment count plus one. Other
/// predicates may remain undecided. Resource refusal stops the search.
pub(super) fn point_evidence_loop_winding(
    boundary: &CurveRegionBoundaryLoop2,
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<RetainedRayWinding>> {
    let fragments = decided!(prepare_point_ray_fragments(boundary, policy)?, Ok);
    let mut reason = UncertaintyReason::Boundary;
    for slope in 0..fragments.len().saturating_mul(2).saturating_add(1) {
        let Ok(slope) = u64::try_from(slope) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        match classification_after_work(prepared_point_ray_winding(
            &fragments,
            point,
            &Real::one(),
            &Real::from(slope),
            false,
            None,
            policy,
        )?) {
            decided @ Classification::Decided(_) => return Ok(decided),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(last) => reason = last,
        }
    }
    Ok(Classification::Uncertain(reason))
}

impl CurveRegion2 {
    /// Report boundary on proved incidence. Otherwise apply the region’s
    /// fill rules to a complete vector in boundary order. A refusal on
    /// any loop stops classification before a partial vector can be used.
    pub(crate) fn classify_point_evidence_by_ray(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RegionPointLocation>> {
        decided!(decided_after_work(()), Ok);
        let mut windings = decided!(workspace(self.data.boundary_loops.len()), Ok);
        for boundary in &self.data.boundary_loops {
            match point_evidence_loop_winding(boundary, point, policy)? {
                Classification::Decided(RetainedRayWinding::Boundary) => {
                    return Ok(Classification::Decided(RegionPointLocation::Boundary));
                }
                Classification::Decided(RetainedRayWinding::Winding(winding)) => {
                    windings.push(winding)
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        self.region_location_from_loop_windings(&windings)
            .map(decided_after_work)
    }

    /// Count each loop along a nonzero ray from a known boundary point,
    /// skipping every incident origin contact. Try native algebraic
    /// predicates first. On geometric uncertainty the general route
    /// checks the source indices, direction and incidence before accepting
    /// the signed counts for chords and minor arcs. A refused algebraic
    /// proof blocks fallback. Invalid inputs remain errors.
    pub(crate) fn point_evidence_loop_windings_from_boundary_side_ray(
        &self,
        point: &CurvePoint2,
        direction_x: Real,
        direction_y: Real,
        source_loop_index: usize,
        source_fragment_index: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<i32>>> {
        decided!(decided_after_work(()), Ok);
        if let CurvePointData2::Algebraic(point) = &point.0 {
            let proof = self.algebraic_loop_windings_from_boundary_side_ray(
                point,
                direction_x.clone(),
                direction_y.clone(),
                source_loop_index,
                source_fragment_index,
                policy,
            );
            match crate::policy::classify_resource_errors(proof)? {
                decided @ Classification::Decided(_) => return Ok(decided),
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => {}
            }
        }
        if self
            .data
            .boundary_loops
            .get(source_loop_index)
            .and_then(|boundary| boundary.fragments().get(source_fragment_index))
            .is_none()
        {
            return Err(CurveError::Topology(
                "retained point side-ray source is outside the boundary".into(),
            ));
        }
        match real_sign(
            &(&direction_x * &direction_x + &direction_y * &direction_y),
            policy,
        ) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "a side-ray squared norm is negative".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let mut windings = decided!(workspace(self.data.boundary_loops.len()), Ok);
        for (index, boundary) in self.data.boundary_loops.iter().enumerate() {
            let fragments = decided!(prepare_point_ray_fragments(boundary, policy)?, Ok);
            match prepared_point_ray_winding(
                &fragments,
                point,
                &direction_x,
                &direction_y,
                true,
                (index == source_loop_index).then_some(source_fragment_index),
                policy,
            )? {
                Classification::Decided(RetainedRayWinding::Winding(winding)) => {
                    windings.push(winding)
                }
                Classification::Decided(RetainedRayWinding::Boundary) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        Ok(decided_after_work(windings))
    }
}
