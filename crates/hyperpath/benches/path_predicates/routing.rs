//! Exact route lengths, machine schedules and obstacle-aware detours.

use super::{Cases, p, r, rq};
use criterion::black_box;
use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    AccelerationLimitedFeedProfileClass, ArcDirection, ExplicitCircularArc, FeedPathElement,
    JerkRampPhaseProposal, JerkRampSpanProposal, LookaheadFeedSchedule, MeanderKeepout,
    MeanderObstacle, MeanderPlacementCandidate, OffsetSide, TangentSpan,
    alternating_detour_meander, certify_acceleration_limited_feed_time,
    certify_acceleration_limited_feed_time_for_path, certify_constant_feed_time,
    certify_constant_feed_time_for_path, certify_corner_lookahead_limits,
    certify_differential_pair_skew, certify_jerk_ramp_feed_schedule, certify_length_extension,
    certify_lookahead_feed_schedule, certify_multi_phase_jerk_ramp_feed_schedule,
    certify_symmetric_jerk_limited_feed_time, certify_symmetric_jerk_limited_feed_time_for_path,
    classify_meander_candidate_slots, classify_meander_placement_slots,
    classify_meander_placement_slots_with_keepouts, keepout_aware_detour_meander,
    length_match_problem, multi_detour_meander, nonuniform_detour_meander,
    obstacle_aware_detour_meander, single_detour_meander,
};
use hyperreal::Real;

/// Check the proposed times and ceilings, then replay side selection and
/// the length of each emitted detour. Mixed feed cases sum element lengths
/// without requiring their endpoints to coincide.
pub(super) fn register(c: &mut impl Cases) {
    let current_length = r(1000);
    let target_length = r(1250);
    let extra_length = r(250);
    c.case(
        "length_match_problem_construction",
        || {
            length_match_problem(
                black_box(current_length.clone()),
                black_box(target_length.clone()),
                black_box(extra_length.clone()),
            )
        },
        |report| assert!(certify_length_extension(report).all_satisfied()),
    );

    let model = length_match_problem(current_length, target_length, extra_length);
    c.case(
        "length_match_hypersolve_certification",
        || certify_length_extension(&model),
        |report| {
            assert_eq!(report.rows.len(), 2);
            assert!(report.all_satisfied())
        },
    );

    let tune_source = strict_segment!(p(0, 0), p(1000, 0));
    let first_pair_route = vec![
        strict_segment!(p(0, 0), p(600, 0)),
        strict_segment!(p(600, 0), p(600, 120)),
    ];
    let second_pair_route = vec![strict_segment!(p(0, 20), p(700, 20))];
    c.fallible(
        "differential_pair_skew_certification",
        || {
            certify_differential_pair_skew(
                &first_pair_route,
                &second_pair_route,
                r(20),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert!(report.certification.all_satisfied()),
    );

    let feed_route = vec![
        strict_segment!(p(0, 0), p(500, 0)),
        strict_segment!(p(500, 0), p(500, 250)),
    ];
    c.fallible(
        "constant_feed_time_certification",
        || certify_constant_feed_time(&feed_route, r(250), r(3), PredicatePolicy::STRICT),
        |report| assert!(report.certification.all_satisfied()),
    );

    let mixed_radius = (r(10) / Real::pi()).unwrap();
    let mixed_feed_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(740, 0))),
        FeedPathElement::ExplicitArc(
            strict_new!(ExplicitCircularArc;
                p(0, 0),
                mixed_radius.clone(),
                Point2::new(mixed_radius.clone(), r(0)),
                Point2::new(-mixed_radius, r(0)),
                ArcDirection::Ccw,
            )
            .unwrap(),
        ),
    ];
    c.fallible(
        "mixed_path_constant_feed_time_certification",
        || {
            certify_constant_feed_time_for_path(
                &mixed_feed_route,
                r(250),
                r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert!(report.certification.all_satisfied()),
    );

    let acceleration_triangular_route = vec![strict_segment!(p(0, 0), p(9, 0))];
    c.fallible(
        "acceleration_limited_feed_time_triangular",
        || {
            certify_acceleration_limited_feed_time(
                &acceleration_triangular_route,
                r(10),
                r(4),
                r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(
                report.profile,
                AccelerationLimitedFeedProfileClass::Triangular
            );
            assert!(report.certification.all_satisfied())
        },
    );

    let mixed_accel_radius = (r(4) / Real::pi()).unwrap();
    let mixed_acceleration_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(5, 0))),
        FeedPathElement::ExplicitArc(
            strict_new!(ExplicitCircularArc;
                p(0, 0),
                mixed_accel_radius.clone(),
                Point2::new(mixed_accel_radius.clone(), r(0)),
                Point2::new(-mixed_accel_radius, r(0)),
                ArcDirection::Ccw,
            )
            .unwrap(),
        ),
    ];
    c.fallible(
        "mixed_path_acceleration_limited_feed_time",
        || {
            certify_acceleration_limited_feed_time_for_path(
                &mixed_acceleration_route,
                r(10),
                r(4),
                r(3),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(
                report.profile,
                AccelerationLimitedFeedProfileClass::Triangular
            );
            assert!(report.certification.all_satisfied())
        },
    );

    let acceleration_feed_route = vec![strict_segment!(p(0, 0), p(1500, 0))];
    c.fallible(
        "acceleration_limited_feed_time_trapezoidal",
        || {
            certify_acceleration_limited_feed_time(
                &acceleration_feed_route,
                r(100),
                r(10),
                r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(
                report.profile,
                AccelerationLimitedFeedProfileClass::Trapezoidal
            );
            assert!(report.certification.all_satisfied())
        },
    );

    let jerk_feed_route = vec![strict_segment!(p(0, 0), p(4000, 0))];
    c.fallible(
        "symmetric_jerk_limited_feed_time",
        || {
            certify_symmetric_jerk_limited_feed_time(
                &jerk_feed_route,
                r(400),
                r(100),
                r(16),
                r(20),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert!(report.certification.all_satisfied()),
    );

    let mixed_jerk_radius = (r(10) / Real::pi()).unwrap();
    let mixed_jerk_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(3990, 0))),
        FeedPathElement::ExplicitArc(
            strict_new!(ExplicitCircularArc;
                p(0, 0),
                mixed_jerk_radius.clone(),
                Point2::new(mixed_jerk_radius.clone(), r(0)),
                Point2::new(-mixed_jerk_radius, r(0)),
                ArcDirection::Ccw,
            )
            .unwrap(),
        ),
    ];
    c.fallible(
        "mixed_path_symmetric_jerk_limited_feed_time",
        || {
            certify_symmetric_jerk_limited_feed_time_for_path(
                &mixed_jerk_route,
                r(400),
                r(100),
                r(16),
                r(20),
                PredicatePolicy::STRICT,
            )
        },
        |report| assert!(report.certification.all_satisfied()),
    );

    let corner_lookahead_spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(100, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(100, 0), p(100, 100))),
        TangentSpan::from_line_segment(&strict_segment!(p(100, 100), p(150, 100))),
    ];
    c.fallible(
        "corner_lookahead_feed_limit_certification",
        || {
            certify_corner_lookahead_limits(
                &corner_lookahead_spans,
                r(10),
                r(20),
                r(25),
                r(4),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.joins.len(), 2);
            assert!(report.all_satisfied())
        },
    );

    let lookahead_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(100, 0))),
        FeedPathElement::Line(strict_segment!(p(100, 0), p(100, 100))),
        FeedPathElement::Line(strict_segment!(p(100, 100), p(150, 100))),
    ];
    let lookahead_schedule = LookaheadFeedSchedule {
        entry_feed: r(0),
        corner_feeds: vec![r(10), r(10)],
        corner_radii: vec![r(4), r(4)],
        exit_feed: r(0),
    };
    c.fallible(
        "lookahead_feed_schedule_certification",
        || {
            certify_lookahead_feed_schedule(
                &lookahead_route,
                &corner_lookahead_spans,
                &lookahead_schedule,
                r(20),
                r(25),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.spans.len(), 3);
            assert!(report.all_satisfied())
        },
    );

    let jerk_ramp_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(5000, 0),))];
    let jerk_ramp = JerkRampSpanProposal {
        start_feed: r(0),
        end_feed: r(100),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(100),
    };
    c.fallible(
        "jerk_ramp_feed_schedule_certification",
        || {
            certify_jerk_ramp_feed_schedule(
                &jerk_ramp_route,
                std::slice::from_ref(&jerk_ramp),
                r(100),
                r(1),
                r(1),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.spans.len(), 1);
            assert!(report.all_satisfied())
        },
    );

    let multi_phase_jerk_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(200, 0),))];
    let multi_phase_jerk = vec![vec![
        JerkRampPhaseProposal {
            path_length: rq(100, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(0),
                end_feed: r(10),
                start_acceleration: r(0),
                end_acceleration: r(2),
                traversal_time: r(10),
            },
        },
        JerkRampPhaseProposal {
            path_length: rq(500, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(10),
                end_feed: r(20),
                start_acceleration: r(2),
                end_acceleration: r(0),
                traversal_time: r(10),
            },
        },
    ]];
    c.fallible(
        "multi_phase_jerk_ramp_schedule_certification",
        || {
            certify_multi_phase_jerk_ramp_feed_schedule(
                &multi_phase_jerk_route,
                &multi_phase_jerk,
                r(20),
                r(2),
                r(1),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.elements.len(), 1);
            assert!(report.all_satisfied())
        },
    );
    c.fallible(
        "single_detour_meander_exact_build",
        || {
            single_detour_meander(
                &tune_source,
                r(250),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.segments.len(), 3);
            assert_eq!(
                report.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
                r(1250)
            )
        },
    );
    c.fallible(
        "multi_detour_meander_exact_build",
        || {
            multi_detour_meander(
                &tune_source,
                r(250),
                4,
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.segments.len(), 12);
            assert_eq!(
                report.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
                r(1250)
            )
        },
    );
    c.fallible(
        "alternating_detour_meander_exact_build",
        || {
            alternating_detour_meander(
                &tune_source,
                r(250),
                4,
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.segments.len(), 12);
            assert_eq!(
                report.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
                r(1250)
            )
        },
    );
    c.fallible(
        "nonuniform_detour_meander_exact_build",
        || {
            nonuniform_detour_meander(
                &tune_source,
                vec![r(25), r(75), r(50)],
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            assert_eq!(report.segments.len(), 9);
            assert_eq!(
                report.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
                r(1300)
            )
        },
    );

    let meander_obstacles = vec![MeanderObstacle {
        min: p(-10, 20),
        max: p(300, 40),
    }];
    c.fallible(
        "obstacle_aware_detour_meander_exact_build",
        || {
            obstacle_aware_detour_meander(
                &tune_source,
                r(250),
                4,
                OffsetSide::Left,
                meander_obstacles.clone(),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            use OffsetSide::{Left, Right};
            assert_eq!(report.selected_sides, [Right, Right, Left, Left]);
            assert_eq!(
                report
                    .meander
                    .exact_axis_length(PredicatePolicy::STRICT)
                    .unwrap(),
                r(1250)
            )
        },
    );
    c.fallible(
        "meander_placement_slot_classification",
        || {
            classify_meander_placement_slots(
                &tune_source,
                r(25),
                4,
                OffsetSide::Left,
                meander_obstacles.clone(),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            use OffsetSide::{Left, Right};
            assert_eq!(
                report
                    .slots
                    .iter()
                    .map(|slot| slot.selected_side)
                    .collect::<Vec<_>>(),
                [Right, Right, Left, Left].map(Some)
            )
        },
    );

    let meander_keepouts = vec![MeanderKeepout::Circular {
        center: p(100, 25),
        radius: r(20),
    }];
    c.fallible(
        "keepout_aware_detour_meander_exact_build",
        || {
            keepout_aware_detour_meander(
                &tune_source,
                r(250),
                4,
                OffsetSide::Left,
                meander_keepouts.clone(),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            use OffsetSide::{Left, Right};
            assert_eq!(report.selected_sides, [Right, Left, Left, Left]);
            assert_eq!(
                report
                    .meander
                    .exact_axis_length(PredicatePolicy::STRICT)
                    .unwrap(),
                r(1250)
            )
        },
    );
    c.fallible(
        "meander_keepout_slot_classification",
        || {
            classify_meander_placement_slots_with_keepouts(
                &tune_source,
                r(25),
                4,
                OffsetSide::Left,
                meander_keepouts.clone(),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            use OffsetSide::{Left, Right};
            assert_eq!(
                report
                    .slots
                    .iter()
                    .map(|slot| slot.selected_side)
                    .collect::<Vec<_>>(),
                [Right, Left, Left, Left].map(Some)
            )
        },
    );

    let arbitrary_meander_candidates = vec![
        MeanderPlacementCandidate {
            base: strict_segment!(p(0, 0), p(150, 0)),
            amplitude: r(10),
        },
        MeanderPlacementCandidate {
            base: strict_segment!(p(175, 0), p(450, 0)),
            amplitude: r(35),
        },
        MeanderPlacementCandidate {
            base: strict_segment!(p(500, 0), p(1000, 0)),
            amplitude: r(20),
        },
    ];
    c.fallible(
        "meander_candidate_slot_classification",
        || {
            classify_meander_candidate_slots(
                arbitrary_meander_candidates.clone(),
                OffsetSide::Left,
                meander_obstacles.clone(),
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            use OffsetSide::{Left, Right};
            assert_eq!(
                report
                    .slots
                    .iter()
                    .map(|slot| slot.selected_side)
                    .collect::<Vec<_>>(),
                [Left, Right, Left].map(Some)
            )
        },
    );
}
