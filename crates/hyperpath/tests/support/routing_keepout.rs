//! Check exact side choices, route length and closed-disc contact for one to eight bumps.

use super::routing_inputs::{p, positive, r, rq};
use hyperlimit::PredicatePolicy;
use hyperpath::{
    LinePathSegment, MeanderKeepout, MeanderObstacle, OffsetSide,
    classify_meander_placement_slots_with_keepouts, keepout_aware_detour_meander,
};

/// Read five bytes for length 41–120, amplitude 1–20, count 1–8,
/// radius 1 through the amplitude, and the preferred side. Short inputs
/// are ignored. The off-route rectangle and notched polygon stay clear.
/// The disc is centered at x = 5 on the preferred run. Every first
/// window reaches past five, so an opposite connector cannot be tangent
/// there. At zero extension the disc can touch the base itself.
pub fn check(data: &[u8]) {
    if data.len() < 5 {
        return;
    }

    let length = 40 + positive(data[0], 80);
    let amplitude = positive(data[1], 20);
    let bump_count = u64::from(data[2] % 8) + 1;
    let radius = positive(data[3], amplitude);
    let side = if data[4] & 1 == 0 {
        OffsetSide::Left
    } else {
        OffsetSide::Right
    };
    let source = LinePathSegment::new(p(0, 0), p(length, 0), PredicatePolicy::STRICT)
        .expect("strict fuzz segment");
    let center_y = match side {
        OffsetSide::Left => amplitude,
        OffsetSide::Right => -amplitude,
    };
    let keepouts = vec![
        MeanderKeepout::Circular {
            center: p(5, center_y),
            radius: r(radius),
        },
        MeanderKeepout::OrthogonalPolygon {
            vertices: vec![
                p(length + 30, length + 30),
                p(length + 40, length + 30),
                p(length + 40, length + 35),
                p(length + 35, length + 35),
                p(length + 35, length + 40),
                p(length + 30, length + 40),
            ],
        },
        MeanderKeepout::Rectangular(MeanderObstacle {
            min: p(length + 10, length + 10),
            max: p(length + 20, length + 20),
        }),
    ];
    let report = classify_meander_placement_slots_with_keepouts(
        &source,
        r(amplitude),
        bump_count,
        side,
        keepouts.clone(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(report.slots.len(), bump_count as usize);
    assert!(report.slots[0].preferred_blocked);

    let bumps = i64::try_from(bump_count).unwrap();
    for (index, slot) in report.slots.iter().enumerate() {
        // The distance to the preferred side is the gap from x = 5
        // to this closed window. Clear denominators before comparison.
        let index = i64::try_from(index).unwrap();
        let blocked =
            index * length <= (5 + radius) * bumps && (index + 1) * length >= (5 - radius) * bumps;
        assert_eq!(slot.base.start().x, rq(index * length, bumps));
        assert_eq!(slot.base.end().x, rq((index + 1) * length, bumps));
        assert_eq!(slot.preferred_blocked, blocked);
        assert!(!slot.opposite_blocked);
        assert_eq!(
            slot.selected_side,
            Some(if blocked { opposite(side) } else { side })
        );
    }
    let straight = keepout_aware_detour_meander(
        &source,
        r(0),
        bump_count,
        side,
        keepouts.clone(),
        PredicatePolicy::STRICT,
    );
    if radius == amplitude {
        assert_eq!(
            straight.unwrap_err(),
            hyperpath::MeanderError::ObstacleConflict
        );
    } else {
        assert_eq!(
            straight.unwrap().meander.segments.as_slice(),
            std::slice::from_ref(&source)
        );
    }
    let extra = 2 * amplitude * bumps;
    let routed = keepout_aware_detour_meander(
        &source,
        r(extra),
        bump_count,
        side,
        keepouts,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(routed.selected_sides.len(), bump_count as usize);
    assert_eq!(routed.selected_sides[0], opposite(side));

    for (slot, selected) in report.slots.iter().zip(&routed.selected_sides) {
        assert_eq!(slot.selected_side, Some(*selected));
    }
    let length_report = routed
        .meander
        .certify_target_length(r(length + extra), PredicatePolicy::STRICT)
        .unwrap();
    assert_eq!(length_report.rows.len(), 3);
    assert!(length_report.all_satisfied());

    let diagonal = LinePathSegment::new(p(0, 0), p(3, 4), PredicatePolicy::STRICT)
        .expect("strict fuzz segment");
    assert_eq!(
        keepout_aware_detour_meander(
            &diagonal,
            r(2),
            1,
            side,
            Vec::new(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        hyperpath::MeanderError::UnsupportedSourceGeometry
    );
}

/// The clear side for a window meeting the disc on its preferred run.
fn opposite(side: OffsetSide) -> OffsetSide {
    match side {
        OffsetSide::Left => OffsetSide::Right,
        OffsetSide::Right => OffsetSide::Left,
    }
}
