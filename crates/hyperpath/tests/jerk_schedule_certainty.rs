//! Whole-phase feed bounds and certified input signs for constant-jerk route-length replay.
use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    FeedPathElement, JerkRampPhaseProposal, JerkRampSpanProposal, LinePathSegment,
    RouteCertificationError, certify_jerk_ramp_feed_schedule,
    certify_multi_phase_jerk_ramp_feed_schedule, plan_monotonic_jerk_transition,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Constructs the directed segment from the origin to (length, 0).
fn line(length: i64) -> FeedPathElement {
    let point = |x| Point2::new(Real::from(x), Real::zero());
    FeedPathElement::Line(
        LinePathSegment::new(point(0), point(length), PredicatePolicy::STRICT).unwrap(),
    )
}

/// Embeds a half-integer feed exactly.
fn half(numerator: i64) -> Real {
    (Real::from(numerator) / Real::from(2)).unwrap()
}

/// Replays an off-midpoint peak and trough at both traversal orientations,
/// including exact contact with each allowed feed boundary.
#[test]
fn jerk_ramp_replay_certifies_the_entire_quadratic_feed_range() {
    // T=6 and a(t)=2−4t/3 put the maximum at t=3/2, where
    // v=v0+3/2. At t=0 and t=3 the feed equals v0.
    // Negating the acceleration produces the corresponding interior minimum.
    for (v0, v1, cap, a0, a1, length, safe) in [
        (30, 6, 32, 2, -6, 78, false),
        (30, 6, 33, 2, -6, 78, true),
        (2, 26, 28, -2, 6, 18, false),
        (3, 27, 28, -2, 6, 21, true),
    ] {
        let route = [line(length)];
        for (start, end, start_acceleration, end_acceleration) in
            [(v0, v1, a0, a1), (v1, v0, -a1, -a0)]
        {
            let ramp = JerkRampSpanProposal {
                start_feed: half(start),
                end_feed: half(end),
                start_acceleration: start_acceleration.into(),
                end_acceleration: end_acceleration.into(),
                traversal_time: 6.into(),
            };
            let phases = [vec![JerkRampPhaseProposal {
                path_length: length.into(),
                ramp: ramp.clone(),
            }]];
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let span = certify_jerk_ramp_feed_schedule(
                    &route,
                    std::slice::from_ref(&ramp),
                    half(cap),
                    6.into(),
                    2.into(),
                    policy,
                )
                .unwrap();
                let multi = certify_multi_phase_jerk_ramp_feed_schedule(
                    &route,
                    &phases,
                    half(cap),
                    6.into(),
                    2.into(),
                    policy,
                )
                .unwrap();
                for report in [
                    &span.spans[0].certification,
                    &multi.elements[0].phases[0].certification,
                ] {
                    assert_eq!(report.all_satisfied(), safe);
                    assert_eq!(report.certified_violation_rows, usize::from(!safe));
                    if !safe {
                        let violation = report
                            .rows
                            .iter()
                            .find(|row| row.status.is_certified_violation())
                            .unwrap();
                        assert_eq!(
                            violation.name.as_ref(),
                            if a0 > 0 {
                                "jerk ramp interior feed cap"
                            } else {
                                "jerk ramp interior feed nonnegative"
                            }
                        );
                    }
                }
                assert_eq!(span.all_satisfied(), safe);
                assert_eq!(multi.all_satisfied(), safe);
                // Both accelerations are nonzero. A shortened replay can
                // prove the endpoint and midpoint checks yet miss the peak.
                if !safe {
                    let mut shortened = span;
                    let replay = &mut shortened.spans[0].certification;
                    assert_eq!(replay.rows.len(), 11);
                    replay.rows.truncate(9);
                    replay.certified_satisfied_rows -= 1;
                    replay.certified_violation_rows -= 1;
                    assert!(replay.all_satisfied());
                    assert!(!shortened.all_satisfied());
                }
            }
        }
    }
}

/// Checks the public verdict against an independent stationary-point calculation
/// for constant, monotone and reversing accelerations on integer-length lines.
/// Only an exact zero endpoint in this integer grid omits the two interior rows.
#[test]
fn quadratic_feed_replay_agrees_with_the_exact_stationary_point() {
    for a0 in -2_i64..=2 {
        for a1 in -2_i64..=2 {
            for v0 in [0, 1, 4, 12] {
                let v1 = v0 + 3 * (a0 + a1);
                let length = 6 * (v0 + 2 * a0 + a1);
                if v1 < 0 || length <= 0 {
                    continue;
                }
                let route = [line(length)];
                let ramp = JerkRampSpanProposal {
                    start_feed: v0.into(),
                    end_feed: v1.into(),
                    start_acceleration: a0.into(),
                    end_acceleration: a1.into(),
                    traversal_time: 6.into(),
                };
                let endpoint_cap = v0.max(v1).max(1);
                for cap in [endpoint_cap, endpoint_cap + 1] {
                    // At a(t)=0 the feed is v0 + 3*a0²/(a0−a1).
                    // Cross-multiply by a positive denominator so the oracle
                    // uses integer arithmetic independent of the replay.
                    let safe = if a0 * a1 < 0 {
                        let denominator = (a0 - a1).abs();
                        let numerator = v0 * denominator + 3 * a0 * a0 * (a0 - a1).signum();
                        (0..=cap * denominator).contains(&numerator)
                    } else {
                        true
                    };
                    let report = certify_jerk_ramp_feed_schedule(
                        &route,
                        std::slice::from_ref(&ramp),
                        cap.into(),
                        2.into(),
                        1.into(),
                        PredicatePolicy::STRICT,
                    )
                    .unwrap();
                    let rows = &report.spans[0].certification.rows;
                    assert_eq!(rows.len(), if a0 == 0 || a1 == 0 { 9 } else { 11 });
                    assert_eq!(rows[7].name.as_ref(), "jerk ramp midpoint feed nonnegative");
                    assert_eq!(rows[8].name.as_ref(), "jerk ramp midpoint feed cap");
                    if rows.len() == 11 {
                        assert_eq!(rows[9].name.as_ref(), "jerk ramp interior feed nonnegative");
                        assert_eq!(rows[10].name.as_ref(), "jerk ramp interior feed cap");
                    }
                    assert_eq!(
                        report.all_satisfied(),
                        safe,
                        "a0={a0}, a1={a1}, v0={v0}, cap={cap}"
                    );
                    assert_eq!(
                        report.spans[0].certification.has_certified_violation(),
                        !safe
                    );
                }
            }
        }
    }
}

/// A cap near the middle Bernstein control still has macroscopic headroom
/// over the peak. A cap just below the actual maximum must never certify.
#[test]
fn jerk_ramp_checks_a_symbolic_cap_at_the_control_and_at_the_peak() {
    let route = [line(78)];
    let ramp = JerkRampSpanProposal {
        start_feed: 15.into(),
        end_feed: 3.into(),
        start_acceleration: 2.into(),
        end_acceleration: (-6).into(),
        traversal_time: 6.into(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let replay = |cap| {
            certify_jerk_ramp_feed_schedule(
                &route,
                std::slice::from_ref(&ramp),
                cap,
                6.into(),
                2.into(),
                policy,
            )
            .unwrap()
        };
        let epsilon = hidden_positive();
        // The exact maximum is 33/2 while the middle control is 21.
        for cap in [Real::from(21) + &epsilon, Real::from(21) - &epsilon] {
            assert!(replay(cap).all_satisfied());
        }
        let unsafe_report = replay(half(33) - epsilon);
        assert_eq!(unsafe_report.first_unsatisfied_span(), Some(0));
        let rows = &unsafe_report.spans[0].certification.rows;
        let bound = rows
            .iter()
            .find(|row| row.name.as_ref() == "jerk ramp interior feed cap")
            .unwrap();
        assert!(bound.status.is_unknown() || bound.status.is_certified_violation());
        assert!(
            rows.iter()
                .filter(|row| row.name != bound.name)
                .all(|row| row.status.is_certified_satisfied())
        );
    }
}

/// An unresolved start feed cannot become a valid zero, and a positive duration
/// below the approximation floor cannot be diagnosed as exactly zero.
#[test]
fn jerk_schedule_input_signs_require_certificates_under_both_policies() {
    let route = [line(1)];
    let tiny = hidden_positive();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (start_feed, traversal_time) in
            [(-tiny.clone(), Real::one()), (Real::one(), tiny.clone())]
        {
            let ramp = JerkRampSpanProposal {
                start_feed,
                end_feed: Real::one(),
                start_acceleration: Real::zero(),
                end_acceleration: Real::zero(),
                traversal_time,
            };
            let phase = JerkRampPhaseProposal {
                path_length: Real::one(),
                ramp: ramp.clone(),
            };
            assert_eq!(
                certify_jerk_ramp_feed_schedule(
                    &route,
                    &[ramp],
                    2.into(),
                    1.into(),
                    1.into(),
                    policy
                )
                .unwrap_err(),
                RouteCertificationError::PredicateUnresolved
            );
            assert_eq!(
                certify_multi_phase_jerk_ramp_feed_schedule(
                    &route,
                    &[vec![phase]],
                    2.into(),
                    1.into(),
                    1.into(),
                    policy
                )
                .unwrap_err(),
                RouteCertificationError::PredicateUnresolved
            );
        }
        assert_eq!(
            plan_monotonic_jerk_transition(
                &route[0],
                -tiny.clone(),
                1.into(),
                2.into(),
                1.into(),
                1.into(),
                policy
            )
            .unwrap_err(),
            RouteCertificationError::PredicateUnresolved
        );
    }
}

/// A one-unit move at constant unit feed is valid. A span whose replay
/// has become unresolved must stop certifying the schedule.
#[test]
fn current_residual_rows_reach_the_jerk_schedule_verdict() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let ramp = JerkRampSpanProposal {
            start_feed: Real::one(),
            end_feed: Real::one(),
            start_acceleration: Real::zero(),
            end_acceleration: Real::zero(),
            traversal_time: Real::one(),
        };
        let mut report = certify_jerk_ramp_feed_schedule(
            &[line(1)],
            &[ramp],
            2.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert!(report.all_satisfied());
        assert_eq!(report.first_unsatisfied_span(), None);
        report.spans[0].certification.rows[0].status =
            hypersolve::CertifiedCandidateStatus::BoundedUnknown {
                min_precision: -512,
            };
        assert!(!report.all_satisfied());
        assert_eq!(report.first_unsatisfied_span(), Some(0));
    }
}

/// Two constant one-second moves cover three units, but their feeds jump from one to two.
#[test]
fn dropping_a_failed_continuity_check_cannot_certify_a_feed_jump() {
    let phases = [1, 2].map(|feed| JerkRampPhaseProposal {
        path_length: feed.into(),
        ramp: JerkRampSpanProposal {
            start_feed: feed.into(),
            end_feed: feed.into(),
            start_acceleration: Real::zero(),
            end_acceleration: Real::zero(),
            traversal_time: Real::one(),
        },
    });
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report = certify_multi_phase_jerk_ramp_feed_schedule(
            &[line(3)],
            &[phases.to_vec()],
            2.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert!(!report.all_satisfied());
        let element = &mut report.elements[0];
        assert_eq!(element.first_unsatisfied_phase(), None);
        assert!(element.length_certification.all_satisfied());
        assert!(element.continuity.pop().unwrap().has_certified_violation());
        assert!(!element.all_satisfied());
        assert_eq!(report.first_unsatisfied_element(), Some(0));
        report.elements.clear();
        assert!(!report.all_satisfied());
    }
}

/// A two-phase transition needs both proposals, both ordered replays and both continuity equations.
#[test]
fn transition_evidence_must_match_the_two_phase_construction() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut plan = plan_monotonic_jerk_transition(
            &line(2),
            1.into(),
            1.into(),
            2.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert!(plan.all_satisfied());
        plan.certification.phases.swap(0, 1);
        assert_eq!(plan.certification.first_unsatisfied_phase(), Some(0));
        assert!(!plan.all_satisfied());
        plan.certification.phases.swap(0, 1);
        let mut partial = plan.clone();
        partial.phases.pop();
        assert!(!partial.all_satisfied());
        let continuity = &mut plan.certification.continuity[0];
        continuity.rows.pop();
        continuity.certified_satisfied_rows -= 1;
        assert!(continuity.all_satisfied());
        assert!(!plan.all_satisfied());
    }
}

/// A nonempty schedule needs ordered spans and a signed residual for each bound.
#[test]
fn a_span_verdict_requires_the_retained_kinematic_rows() {
    let ramp = JerkRampSpanProposal {
        start_feed: Real::one(),
        end_feed: Real::one(),
        start_acceleration: Real::zero(),
        end_acceleration: Real::zero(),
        traversal_time: Real::one(),
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report = certify_jerk_ramp_feed_schedule(
            &[line(1)],
            std::slice::from_ref(&ramp),
            1.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert!(report.all_satisfied());
        report.spans[0].certification.rows[0].signed_residual = None;
        assert_eq!(report.first_unsatisfied_span(), Some(0));
        assert!(!report.all_satisfied());
        report.spans.clear();
        assert!(!report.all_satisfied());
    }
}

/// A one-second constant feed covers exactly that many length units.
fn constant_phase(feed: i64) -> JerkRampPhaseProposal {
    JerkRampPhaseProposal {
        path_length: feed.into(),
        ramp: JerkRampSpanProposal {
            start_feed: feed.into(),
            end_feed: feed.into(),
            start_acceleration: Real::zero(),
            end_acceleration: Real::zero(),
            traversal_time: Real::one(),
        },
    }
}

/// The second span is too long for its feed. Its length violation cannot
/// disappear by retaining only the first, valid span.
#[test]
fn a_jerk_schedule_needs_every_original_span() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report = certify_jerk_ramp_feed_schedule(
            &[line(1), line(2)],
            &[constant_phase(1).ramp, constant_phase(1).ramp],
            2.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert_eq!(report.first_unsatisfied_span(), Some(1));
        assert!(
            report
                .spans
                .pop()
                .unwrap()
                .certification
                .has_certified_violation()
        );
        assert!(report.spans[0].certification.all_satisfied());
        assert!(!report.all_satisfied());
        assert_eq!(report.first_unsatisfied_span(), Some(1));
    }
}

/// Each single phase is locally valid but the final element needs two units.
#[test]
fn a_phase_schedule_needs_every_original_element() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report = certify_multi_phase_jerk_ramp_feed_schedule(
            &[line(1), line(2)],
            &[vec![constant_phase(1)], vec![constant_phase(1)]],
            2.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert_eq!(report.first_unsatisfied_element(), Some(1));
        let last = report.elements.pop().unwrap();
        assert_eq!(last.first_unsatisfied_phase(), None);
        assert!(last.length_certification.has_certified_violation());
        assert!(!report.all_satisfied());
        assert_eq!(report.first_unsatisfied_element(), Some(1));
    }
}

/// Removing a phase and its failed boundary leaves a consistent prefix
/// with a stale, successful length sum for the longer chain.
#[test]
fn paired_phase_and_continuity_deletions_cannot_hide_a_jump() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut report = certify_multi_phase_jerk_ramp_feed_schedule(
            &[line(3)],
            &[vec![constant_phase(1), constant_phase(2)]],
            2.into(),
            1.into(),
            1.into(),
            policy,
        )
        .unwrap();
        assert_eq!(report.first_unsatisfied_element(), Some(0));
        let element = &mut report.elements[0];
        assert!(element.length_certification.all_satisfied());
        assert!(element.continuity.pop().unwrap().has_certified_violation());
        assert!(element.phases.pop().unwrap().certification.all_satisfied());
        assert!(!element.all_satisfied());
        assert_eq!(element.first_unsatisfied_phase(), Some(1));
        assert_eq!(report.first_unsatisfied_element(), Some(0));
    }
}

/// Inject one refusal for a known schedule allocation on the current thread.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// Deny exactly the parent failure's 17-span reservation. Retry the same inputs.
#[test]
fn rejected_jerk_span_storage_is_retryable() {
    use hyperpath::JerkRampSpanReport;
    let route = vec![line(1); 17];
    let proposals = vec![constant_phase(1).ramp; route.len()];
    let layout = std::alloc::Layout::array::<JerkRampSpanReport>(route.len()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let build = || {
            certify_jerk_ramp_feed_schedule(
                &route,
                &proposals,
                1.into(),
                1.into(),
                1.into(),
                policy,
            )
        };
        assert_eq!(
            test_allocation::refuse(Some(layout), 0, build).unwrap_err(),
            RouteCertificationError::StorageUnavailable {
                elements: route.len(),
                element_bytes: size_of::<JerkRampSpanReport>(),
            }
        );
        let retry = build().unwrap();
        assert_eq!(retry.spans.len(), route.len());
        assert!(retry.all_satisfied());
    }
}

/// Deny each outer array in turn. Refusing continuity storage after all
/// local checks succeeded must still prevent publication of the element.
#[test]
fn rejected_phase_tables_cannot_yield_a_partial_schedule() {
    use hyperpath::{JerkRampElementPhaseReport, JerkRampPhaseReport};
    use hypersolve::{CandidateCertificationReport, Variable};
    use std::alloc::Layout;
    let route = [line(18)];
    let phases = [vec![constant_phase(1); 18]];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let build = || {
            certify_multi_phase_jerk_ramp_feed_schedule(
                &route,
                &phases,
                1.into(),
                1.into(),
                1.into(),
                policy,
            )
        };
        for (elements, layout) in [
            (1, Layout::new::<JerkRampElementPhaseReport>()),
            (18, Layout::array::<Variable>(18).unwrap()),
            (18, Layout::array::<JerkRampPhaseReport>(18).unwrap()),
            (
                17,
                Layout::array::<CandidateCertificationReport>(17).unwrap(),
            ),
        ] {
            assert_eq!(
                test_allocation::refuse(Some(layout), 0, build).unwrap_err(),
                RouteCertificationError::StorageUnavailable {
                    elements,
                    element_bytes: layout.size() / elements,
                }
            );
            let retry = build().unwrap();
            assert_eq!(retry.elements[0].continuity.len(), 17);
            assert!(retry.all_satisfied());
        }
    }
}

/// Even a passing local replay is surplus after the original final phase.
#[test]
fn extra_phase_with_a_complete_boundary_still_changes_the_chain() {
    let mut report = certify_multi_phase_jerk_ramp_feed_schedule(
        &[line(2)],
        &[vec![constant_phase(1); 2]],
        1.into(),
        1.into(),
        1.into(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(report.all_satisfied());
    let element = &mut report.elements[0];
    let mut copy = element.phases[1].clone();
    copy.index = 2;
    element.phases.push(copy);
    element.continuity.push(element.continuity[0].clone());
    assert_eq!(element.first_unsatisfied_phase(), Some(2));
    assert_eq!(report.first_unsatisfied_element(), Some(0));
    assert!(!report.all_satisfied());
}
