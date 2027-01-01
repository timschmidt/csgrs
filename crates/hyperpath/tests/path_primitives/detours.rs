//! Check exact detour lengths, traversal and the special cases of zero extension.

use super::*;

/// Two three-unit legs add six to the ten-unit baseline. Check each endpoint and certify
/// the resulting length of 16.
#[test]
fn single_detour_meander_adds_exact_length_and_certifies_target() {
    let source = strict_segment!(p(0, 0), p(10, 0));
    let meander =
        single_detour_meander(&source, r(6), OffsetSide::Left, PredicatePolicy::STRICT).unwrap();

    assert_eq!(meander.amplitude, r(3));
    assert_eq!(meander.segments.len(), 3);
    assert_eq!(meander.segments[0].start(), &p(0, 0));
    assert_eq!(meander.segments[0].end(), &p(0, 3));
    assert_eq!(meander.segments[1].start(), &p(0, 3));
    assert_eq!(meander.segments[1].end(), &p(10, 3));
    assert_eq!(meander.segments[2].start(), &p(10, 3));
    assert_eq!(meander.segments[2].end(), &p(10, 0));
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(16)
    );
    assert!(
        meander
            .certify_target_length(r(16), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// A zero extension retains the original segment. Distinguish a negative request from an
/// unsupported diagonal base.
#[test]
fn single_detour_meander_handles_zero_and_rejects_invalid_inputs() {
    let source = strict_segment!(p(0, 0), p(10, 0));
    let diagonal = strict_segment!(p(0, 0), p(1, 1));

    let zero =
        single_detour_meander(&source, r(0), OffsetSide::Left, PredicatePolicy::STRICT).unwrap();
    assert_eq!(zero.segments, vec![source.clone()]);
    assert_eq!(
        zero.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(10)
    );
    assert_eq!(
        single_detour_meander(&source, r(-1), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        MeanderError::NegativeExtraLength
    );
    assert_eq!(
        single_detour_meander(&diagonal, r(2), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        MeanderError::UnsupportedSourceGeometry
    );
}

/// Divide twelve units into three equal windows and add two units on each outward and
/// return leg. Verify the 24-unit path length.
#[test]
fn multi_detour_meander_splits_source_and_certifies_exact_length() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let meander =
        multi_detour_meander(&source, r(12), 3, OffsetSide::Left, PredicatePolicy::STRICT).unwrap();

    assert_eq!(meander.bump_count, 3);
    assert_eq!(meander.amplitude, r(2));
    assert_eq!(meander.segments.len(), 9);
    assert_eq!(meander.segments[0].start(), &p(0, 0));
    assert_eq!(meander.segments[0].end(), &p(0, 2));
    assert_eq!(meander.segments[1].start(), &p(0, 2));
    assert_eq!(meander.segments[1].end(), &p(4, 2));
    assert_eq!(meander.segments[2].end(), &p(4, 0));
    // Equal adjacent bumps retrace each common connector in reverse.
    for join in [3, 6] {
        let incoming = &meander.segments[join - 1];
        let outgoing = &meander.segments[join];
        assert_eq!(incoming.end(), outgoing.start());
        assert_eq!(incoming.start(), outgoing.end());
    }
    assert_eq!(meander.segments[7].start(), &p(8, 2));
    assert_eq!(meander.segments[7].end(), &p(12, 2));
    assert!(
        meander
            .segments
            .windows(2)
            .all(|pair| pair[0].end() == pair[1].start())
    );
    assert_eq!(meander.segments[8].end(), source.end());
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(24)
    );
    assert!(
        meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// On a descending segment left means increasing x. Check both detours and distinguish
/// zero bumps from negative extension.
#[test]
fn multi_detour_meander_handles_vertical_reversed_and_rejects_bad_bumps() {
    let vertical = strict_segment!(p(0, 10), p(0, 0));
    let meander = multi_detour_meander(
        &vertical,
        r(8),
        2,
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(meander.amplitude, r(2));
    assert_eq!(meander.segments.len(), 6);
    assert_eq!(meander.segments[0].start(), &p(0, 10));
    assert_eq!(meander.segments[0].end(), &p(2, 10));
    assert_eq!(meander.segments[1].end(), &p(2, 5));
    assert_eq!(meander.segments[5].end(), &p(0, 0));
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(18)
    );
    assert_eq!(
        multi_detour_meander(
            &vertical,
            r(8),
            0,
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::ZeroBumps
    );
    assert_eq!(
        multi_detour_meander(
            &vertical,
            r(-1),
            2,
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::NegativeExtraLength
    );
}

/// Successive horizontal runs at heights 2, −2 and 2 must preserve the requested
/// twelve-unit extension.
#[test]
fn alternating_detour_meander_flips_sides_and_certifies_length() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let meander =
        alternating_detour_meander(&source, r(12), 3, OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(meander.bump_count, 3);
    assert_eq!(meander.amplitude, r(2));
    assert_eq!(meander.segments.len(), 9);
    assert_eq!(meander.segments[0].end(), &p(0, 2));
    assert_eq!(meander.segments[1].end(), &p(4, 2));
    assert_eq!(meander.segments[3].end(), &p(4, -2));
    assert_eq!(meander.segments[4].end(), &p(8, -2));
    assert_eq!(meander.segments[6].end(), &p(8, 2));
    assert_eq!(meander.segments[7].end(), &p(12, 2));
    assert!(
        meander
            .segments
            .windows(2)
            .all(|pair| pair[0].end() == pair[1].start())
    );
    assert_eq!(meander.segments[8].end(), source.end());
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(24)
    );
    assert!(
        meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// Keep the ordered amplitudes 1, 3 and 2 across three windows. Each contributes twice
/// its value to the total length.
#[test]
fn nonuniform_detour_meander_retains_amplitudes_and_certifies_length() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let meander = nonuniform_detour_meander(
        &source,
        vec![r(1), r(3), r(2)],
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(meander.amplitudes, vec![r(1), r(3), r(2)]);
    assert_eq!(meander.extra_length, r(12));
    assert_eq!(meander.segments.len(), 9);
    assert_eq!(meander.segments[0].end(), &p(0, 1));
    assert_eq!(meander.segments[1].end(), &p(4, 1));
    assert_eq!(meander.segments[3].end(), &p(4, 3));
    assert_eq!(meander.segments[4].end(), &p(8, 3));
    assert_eq!(meander.segments[6].end(), &p(8, 2));
    assert_eq!(meander.segments[7].end(), &p(12, 2));
    assert!(
        meander
            .segments
            .windows(2)
            .all(|pair| pair[0].end() == pair[1].start())
    );
    assert_eq!(meander.segments[8].end(), source.end());
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(24)
    );
    assert!(
        meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// Reject absent or negative amplitudes. Two zero amplitudes retain a single original
/// segment with no added length.
#[test]
fn nonuniform_detour_meander_rejects_empty_and_negative_amplitudes() {
    let source = strict_segment!(p(0, 0), p(12, 0));

    assert_eq!(
        nonuniform_detour_meander(&source, vec![], OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        MeanderError::ZeroBumps
    );
    assert_eq!(
        nonuniform_detour_meander(
            &source,
            vec![r(1), r(-1)],
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::NegativeAmplitude
    );
    let zero = nonuniform_detour_meander(
        &source,
        vec![r(0), r(0)],
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(zero.segments, vec![source]);
    assert_eq!(zero.extra_length, Real::zero());
}

/// Alternating round trips of lengths 2√2 and 2√3 have mean leg
/// length above one. Check measurement, both feed replays and release.
#[test]
fn long_radical_walk_releases_its_measurement_and_feed_reports() {
    let policy = PredicatePolicy::STRICT;
    let mut walk = single_detour_meander(
        &strict_segment!(p(0, 0), p(1, 0)),
        r(0),
        OffsetSide::Left,
        policy,
    )
    .unwrap();
    let legs = [2, 3].map(|n| {
        let end = Point2::new(r(n).sqrt().unwrap(), r(0));
        [
            strict_segment!(p(0, 0), end.clone()),
            strict_segment!(end, p(0, 0)),
        ]
    });
    let count = 16_384;
    walk.segments = legs.into_iter().flatten().cycle().take(count).collect();
    let total = walk.exact_axis_length(policy).unwrap();
    let size = total.representation_size(4 * count);
    assert!(size.complete && size.depth <= 32, "{size:?}");
    assert_eq!(
        hyperlimit::classify_real_sign(&(total - r(count as i64)), policy).value(),
        Some(hyperlimit::Sign::Positive)
    );
    let axial = certify_constant_feed_time(&walk.segments, r(1), r(count as i64), policy).unwrap();
    assert!(axial.certification.has_certified_violation());
    let mixed = walk
        .segments
        .into_iter()
        .map(FeedPathElement::Line)
        .collect::<Vec<_>>();
    let replay =
        certify_constant_feed_time_for_path(&mixed, r(1), r(count as i64), policy).unwrap();
    assert!(replay.certification.has_certified_violation());
}

/// In the middle window a zero height keeps the baseline. The first
/// and last heights add one and three units to the original length.
#[test]
fn zero_height_inside_a_walk_preserves_its_window() {
    let source = strict_segment!(p(9, 0), p(0, 0));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let walk = nonuniform_detour_meander(
            &source,
            vec![rq(1, 2), r(0), rq(3, 2)],
            OffsetSide::Left,
            policy,
        )
        .unwrap();
        let points = [
            p(9, 0),
            pq(9, 1, -1, 2),
            pq(6, 1, -1, 2),
            p(6, 0),
            p(3, 0),
            pq(3, 1, -3, 2),
            pq(0, 1, -3, 2),
            p(0, 0),
        ];
        assert_eq!(walk.segments.len(), points.len() - 1);
        for (leg, pair) in walk.segments.iter().zip(points.windows(2)) {
            assert_eq!(leg.start(), &pair[0]);
            assert_eq!(leg.end(), &pair[1]);
        }
        assert_eq!(walk.extra_length, r(4));
        assert_eq!(walk.exact_axis_length(policy).unwrap(), r(13));
        assert!(
            walk.certify_target_length(r(13), policy)
                .unwrap()
                .all_satisfied()
        );
    }
}

/// The extension scalar must survive 49,152 emitted legs. Alternating
/// √2 and √3 excursions add between three and four units per window
/// on average. Bound the depth before dropping the entire proposal.
#[test]
fn nonuniform_radical_heights_keep_the_extension_shallow() {
    let n = 16_384;
    let source = strict_segment!(p(0, 0), p(n, 0));
    let heights = [2, 3]
        .map(|i| r(i).sqrt().unwrap())
        .into_iter()
        .cycle()
        .take(n as usize)
        .collect();
    let walk =
        nonuniform_detour_meander(&source, heights, OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(walk.segments.len(), 3 * n as usize);
    assert_eq!(walk.segments.last().unwrap().end(), source.end());
    let size = walk.extra_length.representation_size(8 * n as usize);
    assert!(size.complete && size.depth <= 32, "{size:?}");
    for gap in [&walk.extra_length - r(3 * n), r(4 * n) - &walk.extra_length] {
        assert_eq!(
            hyperlimit::classify_real_sign(&gap, PredicatePolicy::STRICT).value(),
            Some(hyperlimit::Sign::Positive)
        );
    }
}
