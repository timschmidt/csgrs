//! Independent contact and separation witnesses for closed meander keepouts.

#[path = "support/routing_inputs.rs"]
pub mod routing_inputs;

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    LinePathSegment, MeanderError, MeanderKeepout, MeanderObstacle, OffsetSide,
    classify_meander_placement_slots_with_keepouts, keepout_aware_detour_meander,
    obstacle_aware_detour_meander,
};
use routing_inputs::{p, r};

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Run the terminal-enabled policy first to catch reuse of a rounded decision.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT];

/// A single closed point, admissible even if its position relative to a wire is unknown.
fn point_obstacle(point: Point2) -> MeanderObstacle {
    MeanderObstacle {
        min: point.clone(),
        max: point,
    }
}

/// A horizontal run with both endpoints included.
fn base(policy: PredicatePolicy) -> LinePathSegment {
    LinePathSegment::new(p(0, 0), p(4, 0), policy).unwrap()
}

/// Check the retained segment and require exact identity on success.
fn retained(
    segment: &LinePathSegment,
    keepouts: Vec<MeanderKeepout>,
    policy: PredicatePolicy,
) -> Result<(), MeanderError> {
    let result =
        keepout_aware_detour_meander(segment, r(0), 1, OffsetSide::Left, keepouts, policy)?;
    assert!(result.selected_sides.is_empty());
    assert_eq!(result.meander.segments, std::slice::from_ref(segment));
    Ok(())
}

/// The obstacle's x position is unresolved at the start. Its y gap is one.
#[test]
fn transverse_separation_clears_a_rectangle() {
    for policy in POLICIES {
        let obstacle = point_obstacle(Point2::new(hidden_positive(), r(1)));
        let segment = base(policy);
        assert_eq!(
            retained(
                &segment,
                vec![MeanderKeepout::Rectangular(obstacle.clone())],
                policy
            ),
            Ok(())
        );
        let routed = obstacle_aware_detour_meander(
            &segment,
            r(0),
            1,
            OffsetSide::Right,
            vec![obstacle],
            policy,
        )
        .unwrap();
        assert_eq!(routed.meander.segments, [segment]);
    }
}

/// A diagonal ends in the box. A missing order between its start and
/// the left wall is irrelevant. A disjoint box above it must also clear.
#[test]
fn diagonal_box_membership_and_separation() {
    for policy in POLICIES {
        for reverse in [false, true] {
            let mut points = [Point2::new(hidden_positive(), r(0)), p(2, 2)];
            if reverse {
                points.reverse();
            }
            let [a, b] = points;
            let segment = LinePathSegment::new(a, b, policy).unwrap();
            for (y, expected) in [(1, Err(MeanderError::ObstacleConflict)), (4, Ok(()))] {
                let obstacle = MeanderObstacle {
                    min: p(0, y),
                    max: p(3, y + 2),
                };
                assert_eq!(
                    retained(
                        &segment,
                        vec![MeanderKeepout::Rectangular(obstacle)],
                        policy
                    ),
                    expected
                );
            }
        }
    }
}

/// The nearest point may not be selectable. The entire supporting line
/// can still miss the disc or an endpoint can lie strictly inside it.
#[test]
fn disc_projection_has_independent_bounds() {
    for policy in POLICIES {
        for end in [p(4, 0), p(4, 4)] {
            let segment = LinePathSegment::new(p(0, 0), end, policy).unwrap();
            for (height, expected) in [(2, Ok(())), (0, Err(MeanderError::ObstacleConflict))] {
                let x = if segment.end().y == r(0) {
                    hidden_positive()
                } else {
                    hidden_positive() - r(height)
                };
                let disc = MeanderKeepout::Circular {
                    center: Point2::new(x, r(height)),
                    radius: r(1),
                };
                assert_eq!(retained(&segment, vec![disc], policy), expected);
            }
        }
    }
}

/// A run ends inside the polygon even though its start is indistinguishable
/// from the left edge. Both windings and traversal directions must block.
#[test]
fn polygon_endpoint_contact_survives_reversal() {
    for policy in POLICIES {
        for reverse in [false, true] {
            let mut points = [Point2::new(hidden_positive(), r(1)), p(2, 1)];
            if reverse {
                points.reverse();
            }
            let [a, b] = points;
            let segment = LinePathSegment::new(a, b, policy).unwrap();
            let mut vertices = vec![p(0, 0), p(3, 0), p(3, 3), p(0, 3)];
            for _ in 0..2 {
                assert_eq!(
                    retained(
                        &segment,
                        vec![MeanderKeepout::OrthogonalPolygon {
                            vertices: vertices.clone()
                        }],
                        policy
                    ),
                    Err(MeanderError::ObstacleConflict)
                );
                vertices.reverse();
            }
        }
    }
}

/// A possible touch cannot clear a route. A known contact elsewhere
/// blocks regardless of input order, including in the rectangle-only API.
#[test]
fn a_second_obstacle_can_prove_contact() {
    for policy in POLICIES {
        let segment = base(policy);
        let possible = point_obstacle(Point2::new(r(1), hidden_positive()));
        let known = point_obstacle(p(3, 0));
        assert_eq!(
            retained(
                &segment,
                vec![MeanderKeepout::Rectangular(possible.clone())],
                policy
            ),
            Err(MeanderError::ObstacleDecisionUnknown)
        );
        let mut obstacles = vec![possible, known];
        for _ in 0..2 {
            let keepouts = obstacles
                .iter()
                .cloned()
                .map(MeanderKeepout::Rectangular)
                .collect();
            assert_eq!(
                retained(&segment, keepouts, policy),
                Err(MeanderError::ObstacleConflict)
            );
            assert_eq!(
                obstacle_aware_detour_meander(
                    &segment,
                    r(0),
                    1,
                    OffsetSide::Left,
                    obstacles.clone(),
                    policy
                )
                .unwrap_err(),
                MeanderError::ObstacleConflict
            );
            obstacles.reverse();
        }
    }
}

/// The left wall of a box may coincide with the outgoing connector.
/// The preferred horizontal run definitely meets it. The opposite side
/// is clear. Check the selected route again as three separate legs.
#[test]
fn later_leg_blocks_only_the_preferred_bump() {
    for policy in POLICIES {
        let segment = base(policy);
        let obstacle = MeanderObstacle {
            min: Point2::new(hidden_positive(), r(1)),
            max: p(2, 2),
        };
        let keepouts = vec![MeanderKeepout::Rectangular(obstacle)];
        let report = classify_meander_placement_slots_with_keepouts(
            &segment,
            r(2),
            1,
            OffsetSide::Left,
            keepouts.clone(),
            policy,
        )
        .unwrap();
        let slot = &report.slots[0];
        assert!(slot.preferred_blocked);
        assert!(!slot.opposite_blocked);
        assert_eq!(slot.selected_side, Some(OffsetSide::Right));
        let routed = keepout_aware_detour_meander(
            &segment,
            r(4),
            1,
            OffsetSide::Left,
            keepouts.clone(),
            policy,
        )
        .unwrap();
        assert_eq!(routed.selected_sides, [OffsetSide::Right]);
        assert_eq!(routed.meander.segments.len(), 3);
        for (leg, (a, b)) in routed.meander.segments.iter().zip([
            (p(0, 0), p(0, -2)),
            (p(0, -2), p(4, -2)),
            (p(4, -2), p(4, 0)),
        ]) {
            assert_eq!((leg.start(), leg.end()), (&a, &b));
            retained(leg, keepouts.clone(), policy).unwrap();
        }
        assert!(
            routed
                .meander
                .certify_target_length(r(8), policy)
                .unwrap()
                .all_satisfied()
        );
    }
}

/// Validate all obstacle inputs before using even a definite hit.
/// A negative radius disproves validity independently of a pending bound.
#[test]
fn invalid_input_takes_precedence_over_contact_and_pending_validation() {
    for policy in POLICIES {
        let segment = base(policy);
        let hit = MeanderKeepout::Rectangular(point_obstacle(p(1, 0)));
        let pending = MeanderObstacle {
            min: p(1, 0),
            max: Point2::new(r(1), hidden_positive()),
        };
        let bad = MeanderKeepout::Circular {
            center: p(0, 0),
            radius: r(-1),
        };
        assert_eq!(
            retained(
                &segment,
                vec![hit.clone(), MeanderKeepout::Rectangular(pending.clone())],
                policy
            ),
            Err(MeanderError::ObstacleDecisionUnknown)
        );
        assert_eq!(
            retained(
                &segment,
                vec![hit, MeanderKeepout::Rectangular(pending.clone()), bad],
                policy
            ),
            Err(MeanderError::NegativeObstacleRadius)
        );
        let reversed = MeanderObstacle {
            min: p(1, 0),
            max: p(0, 0),
        };
        assert_eq!(
            obstacle_aware_detour_meander(
                &segment,
                r(0),
                1,
                OffsetSide::Left,
                vec![pending, reversed],
                policy
            )
            .unwrap_err(),
            MeanderError::InvalidObstacleBounds
        );
    }
}

/// A complete slot report needs both decisions. Emission needs the
/// preferred side proved clear, or a proved hit and a clear alternative.
#[test]
fn a_clear_preferred_side_needs_no_opposite_verdict() {
    for policy in POLICIES {
        let source = base(policy);
        let possible = point_obstacle(Point2::new(r(1), -r(2) + hidden_positive()));
        let keepouts = vec![MeanderKeepout::Rectangular(possible.clone())];
        assert_eq!(
            classify_meander_placement_slots_with_keepouts(
                &source,
                r(2),
                1,
                OffsetSide::Left,
                keepouts.clone(),
                policy
            )
            .unwrap_err(),
            MeanderError::ObstacleDecisionUnknown
        );
        assert_eq!(
            keepout_aware_detour_meander(
                &source,
                r(4),
                1,
                OffsetSide::Right,
                keepouts.clone(),
                policy
            )
            .unwrap_err(),
            MeanderError::ObstacleDecisionUnknown
        );
        let route = keepout_aware_detour_meander(
            &source,
            r(4),
            1,
            OffsetSide::Left,
            keepouts.clone(),
            policy,
        )
        .unwrap();
        assert_eq!(route.selected_sides, [OffsetSide::Left]);
        let other = obstacle_aware_detour_meander(
            &source,
            r(4),
            1,
            OffsetSide::Left,
            vec![possible],
            policy,
        )
        .unwrap();
        assert_eq!(other.selected_sides, route.selected_sides);
        assert_eq!(other.meander, route.meander);
        for leg in &route.meander.segments {
            retained(leg, keepouts.clone(), policy).unwrap();
        }
    }
}

/// One fully blocked window rules out the complete route even when a
/// different window has unresolved incidence. Reports still require both verdicts.
#[test]
fn a_blocked_window_precludes_a_complete_route() {
    for policy in POLICIES {
        let source = base(policy);
        for (x, y) in [(1, 3), (3, 1)] {
            let possible = point_obstacle(Point2::new(r(x), r(2) + hidden_positive()));
            let blocked = MeanderObstacle {
                min: p(y, -3),
                max: p(y, 3),
            };
            let rectangles = vec![possible, blocked];
            let keepouts = rectangles
                .iter()
                .cloned()
                .map(MeanderKeepout::Rectangular)
                .collect::<Vec<_>>();
            assert_eq!(
                classify_meander_placement_slots_with_keepouts(
                    &source,
                    r(2),
                    2,
                    OffsetSide::Left,
                    keepouts.clone(),
                    policy
                )
                .unwrap_err(),
                MeanderError::ObstacleDecisionUnknown
            );
            assert_eq!(
                keepout_aware_detour_meander(&source, r(8), 2, OffsetSide::Left, keepouts, policy)
                    .unwrap_err(),
                MeanderError::ObstacleConflict
            );
            assert_eq!(
                obstacle_aware_detour_meander(
                    &source,
                    r(8),
                    2,
                    OffsetSide::Left,
                    rectangles,
                    policy
                )
                .unwrap_err(),
                MeanderError::ObstacleConflict
            );
        }
    }
}

/// A stationary segment is its own endpoint. Its first coordinate is
/// indistinguishable from the center's, but its distance exceeds the radius.
#[test]
fn stationary_disc_distance_needs_no_projection() {
    for policy in POLICIES {
        let point = LinePathSegment::new(p(0, 0), p(0, 0), policy).unwrap();
        let disc = MeanderKeepout::Circular {
            center: Point2::new(hidden_positive(), r(3)),
            radius: r(1),
        };
        assert_eq!(retained(&point, vec![disc], policy), Ok(()));
    }
}

/// A diagonal enters near a vertex where the incident edge is undecided.
/// Crossing the opposite wall is enough even with two exterior endpoints.
#[test]
fn later_polygon_edge_can_prove_a_crossing() {
    for policy in POLICIES {
        let a = Point2::new(-r(1) + hidden_positive(), -r(1));
        let b = p(5, 5);
        let segment = LinePathSegment::new(a, b, policy).unwrap();
        let vertices = vec![p(0, 0), p(4, 0), p(4, 2), p(0, 2)];
        for i in 0..vertices.len() {
            let mut rotated = vertices.clone();
            rotated.rotate_left(i);
            let shape = MeanderKeepout::OrthogonalPolygon { vertices: rotated };
            assert_eq!(
                retained(&segment, vec![shape], policy),
                Err(MeanderError::ObstacleConflict)
            );
        }
    }
}

/// A negative amplitude rules out the proposal even when an earlier
/// sign or a contact on its unused side lacks a certificate.
#[test]
fn a_proved_negative_amplitude_rejects_the_whole_list() {
    use hyperpath::{
        MeanderPlacementCandidate, classify_meander_candidate_slots,
        classify_meander_candidate_slots_with_keepouts, nonuniform_detour_meander,
    };
    for policy in POLICIES {
        let base = LinePathSegment::new(p(0, 0), p(4, 0), policy).unwrap();
        let side = OffsetSide::Left;
        let candidates = |first| {
            [first, r(-1)]
                .map(|amplitude| MeanderPlacementCandidate {
                    base: base.clone(),
                    amplitude,
                })
                .to_vec()
        };
        let obstacle = point_obstacle(Point2::new(r(2), -hidden_positive() - r(1)));
        let errors = [
            nonuniform_detour_meander(&base, vec![hidden_positive(), r(-1)], side, policy)
                .unwrap_err(),
            classify_meander_candidate_slots(candidates(hidden_positive()), side, vec![], policy)
                .unwrap_err(),
            classify_meander_candidate_slots_with_keepouts(
                candidates(r(1)),
                side,
                vec![MeanderKeepout::Rectangular(obstacle.clone())],
                policy,
            )
            .unwrap_err(),
        ];
        assert_eq!(errors, [MeanderError::NegativeAmplitude; 3]);
        let mut undecided = candidates(r(1));
        undecided[1].amplitude = hidden_positive();
        assert_eq!(
            classify_meander_candidate_slots(undecided, side, vec![obstacle], policy).unwrap_err(),
            MeanderError::ObstacleDecisionUnknown
        );
        assert_eq!(
            nonuniform_detour_meander(&base, vec![hidden_positive(), r(1)], side, policy)
                .unwrap_err(),
            MeanderError::PredicateUnresolved
        );
    }
}
