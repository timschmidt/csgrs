//! Check equal windows, closed keepout contact and route selection.

use super::*;

/// A rectangle blocks the first upper detour. Keep the obstacle and chosen sides, then
/// replay the full length after switching that window.
#[test]
fn obstacle_aware_detour_meander_selects_clear_side_and_certifies_length() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let obstacle = MeanderObstacle {
        min: p(-1, 1),
        max: p(2, 3),
    };
    let routed = obstacle_aware_detour_meander(
        &source,
        r(12),
        3,
        OffsetSide::Left,
        vec![obstacle.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        routed.selected_sides,
        vec![OffsetSide::Right, OffsetSide::Left, OffsetSide::Left]
    );
    assert_eq!(routed.obstacles, vec![obstacle]);
    assert_eq!(routed.meander.bump_count, 3);
    assert_eq!(routed.meander.amplitude, r(2));
    assert_eq!(routed.meander.segments[0].end(), &p(0, -2));
    assert_eq!(routed.meander.segments[1].end(), &p(4, -2));
    assert_eq!(routed.meander.segments[3].end(), &p(4, 2));
    assert_eq!(
        routed
            .meander
            .exact_axis_length(PredicatePolicy::STRICT)
            .unwrap(),
        r(24)
    );
    assert!(
        routed
            .meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// Check the exact first window and both blockage flags. Only that window must abandon
/// the preferred left side.
#[test]
fn meander_placement_slots_report_exact_side_blockage() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let obstacle = MeanderObstacle {
        min: p(-1, 1),
        max: p(3, 3),
    };
    let report = classify_meander_placement_slots(
        &source,
        r(2),
        3,
        OffsetSide::Left,
        vec![obstacle.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.source, source);
    assert_eq!(report.amplitude, r(2));
    assert_eq!(report.obstacles, vec![obstacle]);
    assert_eq!(report.slots.len(), 3);
    for (index, slot) in report.slots.iter().enumerate() {
        assert_eq!(slot.index, index as u64);
        assert_eq!(slot.preferred_side, OffsetSide::Left);
        assert_eq!(slot.opposite_side, OffsetSide::Right);
        assert_eq!(slot.base.start(), &p(4 * index as i64, 0));
        assert_eq!(slot.base.end(), &p(4 * (index + 1) as i64, 0));
        assert_eq!(slot.preferred_blocked, index == 0);
        assert!(!slot.opposite_blocked);
    }
    assert_eq!(report.slots[0].index, 0);
    assert_eq!(report.slots[0].base.start(), &p(0, 0));
    assert_eq!(report.slots[0].base.end(), &p(4, 0));
    assert_eq!(report.slots[0].amplitude, r(2));
    assert!(report.slots[0].preferred_blocked);
    assert!(!report.slots[0].opposite_blocked);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Right));
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Left));
    assert_eq!(report.slots[2].selected_side, Some(OffsetSide::Left));
}

/// A unit disk at (2, 2) blocks the first upper run. Retain the disk and choose right,
/// left, left in window order.
#[test]
fn meander_keepout_slots_block_against_exact_circular_obstacles() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let keepout = MeanderKeepout::Circular {
        center: p(2, 2),
        radius: r(1),
    };
    let report = classify_meander_placement_slots_with_keepouts(
        &source,
        r(2),
        3,
        OffsetSide::Left,
        vec![keepout.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.source, source);
    assert_eq!(report.amplitude, r(2));
    assert_eq!(report.keepouts, vec![keepout]);
    assert_eq!(report.slots.len(), 3);
    assert!(report.slots[0].preferred_blocked);
    assert!(!report.slots[0].opposite_blocked);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Right));
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Left));
    assert_eq!(report.slots[2].selected_side, Some(OffsetSide::Left));
}

/// A concave orthogonal keepout covers part of the first two preferred runs. Both must
/// switch while the third remains left.
#[test]
fn meander_keepout_slots_block_against_exact_orthogonal_polygons() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let keepout = MeanderKeepout::OrthogonalPolygon {
        vertices: vec![p(2, 1), p(7, 1), p(7, 3), p(5, 3), p(5, 5), p(2, 5)],
    };
    let report = classify_meander_placement_slots_with_keepouts(
        &source,
        r(2),
        3,
        OffsetSide::Left,
        vec![keepout.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.keepouts, vec![keepout]);
    assert_eq!(report.slots.len(), 3);
    assert!(report.slots[0].preferred_blocked);
    assert!(!report.slots[0].opposite_blocked);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Right));
    assert!(report.slots[1].preferred_blocked);
    assert!(!report.slots[1].opposite_blocked);
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Right));
    assert_eq!(report.slots[2].selected_side, Some(OffsetSide::Left));
}

/// Route the first window below a circular keepout and retain the other preferred sides.
/// The candidate still certifies at length 24.
#[test]
fn keepout_aware_detour_meander_routes_around_round_keepouts() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let keepout = MeanderKeepout::Circular {
        center: p(2, 2),
        radius: r(1),
    };
    let routed = keepout_aware_detour_meander(
        &source,
        r(12),
        3,
        OffsetSide::Left,
        vec![keepout.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        routed.selected_sides,
        vec![OffsetSide::Right, OffsetSide::Left, OffsetSide::Left]
    );
    assert_eq!(routed.keepouts, vec![keepout]);
    assert_eq!(routed.meander.bump_count, 3);
    assert_eq!(routed.meander.amplitude, r(2));
    assert_eq!(routed.meander.segments[0].end(), &p(0, -2));
    assert_eq!(routed.meander.segments[1].end(), &p(4, -2));
    assert_eq!(
        routed
            .meander
            .exact_axis_length(PredicatePolicy::STRICT)
            .unwrap(),
        r(24)
    );
    assert!(
        routed
            .meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// Obstacles on both sides leave one reportable window with both flags set and no
/// selected side.
#[test]
fn meander_placement_slots_report_conflicted_windows_without_committing_route() {
    let source = strict_segment!(p(0, 0), p(4, 0));
    let above = MeanderObstacle {
        min: p(-1, 1),
        max: p(5, 3),
    };
    let below = MeanderObstacle {
        min: p(-1, -3),
        max: p(5, -1),
    };
    let report = classify_meander_placement_slots(
        &source,
        r(2),
        1,
        OffsetSide::Left,
        vec![above, below],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.slots.len(), 1);
    assert!(report.slots[0].preferred_blocked);
    assert!(report.slots[0].opposite_blocked);
    assert_eq!(report.slots[0].selected_side, None);
}

/// Distinguish a blocked route from malformed box bounds, a negative radius, a diagonal
/// polygon edge and a self-crossing orthogonal polygon.
#[test]
fn obstacle_aware_detour_meander_rejects_blocked_or_invalid_keepouts() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let above = MeanderObstacle {
        min: p(-1, 1),
        max: p(5, 3),
    };
    let below = MeanderObstacle {
        min: p(-1, -3),
        max: p(5, -1),
    };
    assert_eq!(
        obstacle_aware_detour_meander(
            &source,
            r(12),
            3,
            OffsetSide::Left,
            vec![above, below],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::ObstacleConflict
    );

    let invalid = MeanderObstacle {
        min: p(2, 0),
        max: p(1, 1),
    };
    assert_eq!(
        obstacle_aware_detour_meander(
            &source,
            r(12),
            3,
            OffsetSide::Left,
            vec![invalid],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::InvalidObstacleBounds
    );

    let invalid_disc = MeanderKeepout::Circular {
        center: p(0, 0),
        radius: r(-1),
    };
    assert_eq!(
        classify_meander_placement_slots_with_keepouts(
            &source,
            r(2),
            1,
            OffsetSide::Left,
            vec![invalid_disc],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::NegativeObstacleRadius
    );

    let diagonal_polygon = MeanderKeepout::OrthogonalPolygon {
        vertices: vec![p(0, 0), p(4, 2), p(4, 4), p(0, 4)],
    };
    assert_eq!(
        classify_meander_placement_slots_with_keepouts(
            &source,
            r(2),
            1,
            OffsetSide::Left,
            vec![diagonal_polygon],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::InvalidObstaclePolygon
    );

    let self_intersecting_polygon = MeanderKeepout::OrthogonalPolygon {
        vertices: vec![
            p(0, 0),
            p(4, 0),
            p(4, 4),
            p(2, 4),
            p(2, -1),
            p(1, -1),
            p(1, 4),
            p(0, 4),
        ],
    };
    assert_eq!(
        classify_meander_placement_slots_with_keepouts(
            &source,
            r(2),
            1,
            OffsetSide::Left,
            vec![self_intersecting_polygon],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::InvalidObstaclePolygon
    );
}
