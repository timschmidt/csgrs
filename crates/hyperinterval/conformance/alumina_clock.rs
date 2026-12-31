//! Check the firmware's inverse affine clock through its public wire and estimator APIs.
//! A zero-drift sample spans exactly the device processing time. This fixes the
//! offset, so cross multiplication can check both real-valued edges independently.
//! A separate two-sample fixture checks the intersection under rate uncertainty.

use alumina_clock::{
    BootId, ClockEstimateError, ClockEstimationPolicy, ClockEstimator, ClockFlags,
    ClockHeartbeatResponse, ClockObservation, ClockSource,
};
use alumina_protocol::DeviceCycle;

/// Send time in nanoseconds, chosen to represent exactly 1,000 microseconds.
const SEND: u64 = 1_000_000;
/// Receive time after one microsecond of processing with no transport delay.
const NOW: u64 = SEND + 1_000;

/// Build an exact model with the supplied whole cycles per microsecond and
/// nonnegative cycle offset. The fixtures fit the wire's frequency and count limits.
fn clock(mhz: u64, offset: u64) -> ClockEstimator {
    let mut model = ClockEstimator::new(ClockEstimationPolicy {
        maximum_round_trip_ns: NOW - SEND,
        maximum_device_processing_cycles: mhz,
        maximum_drift_ppm: 0,
        maximum_sample_age_ns: 50_000,
        maximum_schedule_horizon_ns: 1_000_000,
        minimum_schedule_lead_ns: 1_000,
        minimum_samples: 1,
    })
    .unwrap();
    model
        .observe(observation(
            mhz,
            1,
            SEND,
            1_000 * mhz + offset,
            1_001 * mhz + offset,
        ))
        .unwrap();
    model
}

/// Round-trip a one-microsecond exchange with the supplied device timestamps.
fn observation(
    mhz: u64,
    probe_id: u64,
    send: u64,
    receive: u64,
    transmit: u64,
) -> ClockObservation {
    let response = ClockHeartbeatResponse {
        flags: ClockFlags(
            ClockFlags::MONOTONIC | ClockFlags::SHARED_BETWEEN_CORES | ClockFlags::DEADLINE_HEALTHY,
        ),
        counter_bits: 64,
        source: ClockSource::EmbassyMonotonic,
        probe_id,
        ui_send_ns: send,
        boot_id: BootId::new([1; 16]).unwrap(),
        receive_cycle: DeviceCycle(receive),
        transmit_cycle: DeviceCycle(transmit),
        frequency_hz: mhz * 1_000_000,
        minimum_lead_cycles: 1,
        maximum_schedule_horizon_cycles: 100_000,
        queue_horizon_cycles: 5_000,
        maximum_lateness_cycles: 0,
        missed_deadlines: 0,
        command_queue_free: 1,
        work_queue_depth: 1,
    };
    let wire = response.encode().unwrap();
    let decoded = ClockHeartbeatResponse::decode(&wire).unwrap();
    assert_eq!(decoded, response);
    ClockObservation {
        response: decoded,
        ui_receive_ns: send + 1_000,
    }
}

/// At 3 MHz with 100 ppm drift, the rate bounds in cycles per 10^7 ns
/// are 29,997 and 30,003. The first heartbeat supplies the upper offset,
/// the second the lower. Check the retained envelope, not a best-fit clock.
#[test]
fn drift_intersection_rounds_both_inverse_edges_outward() {
    let mut model = ClockEstimator::new(ClockEstimationPolicy {
        maximum_round_trip_ns: 1_000,
        maximum_device_processing_cycles: 3,
        maximum_drift_ppm: 100,
        maximum_sample_age_ns: 50_000,
        maximum_schedule_horizon_ns: 1_000_000,
        minimum_schedule_lead_ns: 1_000,
        minimum_samples: 2,
    })
    .unwrap();
    model
        .observe(observation(3, 1, SEND, 3_000, 3_002))
        .unwrap();
    model
        .observe(observation(3, 2, SEND + 2_000, 3_007, 3_009))
        .unwrap();
    let now = NOW + 2_000;
    // In units of 10^-7 cycles the offset intervals are
    // [-13_003_000, 3_000_000] and [-3_009_000, 13_006_000].
    for first in 3_000..=3_016 {
        for last in first..=3_016 {
            let estimate = |limit| {
                model.estimate_ui_for_cycle_interval(
                    now,
                    DeviceCycle(first),
                    DeviceCycle(last),
                    limit,
                )
            };
            let result = estimate(u64::MAX).unwrap();
            let lo = result.earliest_ui_ns;
            let hi = result.latest_ui_ns;
            let left = first * 10_000_000 - 3_000_000;
            let right = last * 10_000_000 + 3_009_000;
            assert!(lo * 30_003 <= left && left < (lo + 1) * 30_003);
            assert!(right <= hi * 29_997 && hi * 29_997 < right + 29_997);
            let mid = (lo + hi) / 2;
            let radius = hi - mid;
            assert_eq!(
                (result.midpoint_ui_ns, result.uncertainty_ns),
                (mid, radius)
            );
            assert_eq!((result.accepted_samples, result.latest_probe_id), (2, 2));
            assert_eq!(
                (result.earliest_cycle.0, result.latest_cycle.0),
                (first, last)
            );
            assert_eq!(estimate(radius - 1), Err(ClockEstimateError::Uncertainty));
            assert_eq!(estimate(radius), Ok(result));
        }
    }
    assert_eq!(
        model.estimate_ui_for_cycle_interval(
            now + 50_001,
            DeviceCycle(3_000),
            DeviceCycle(3_000),
            u64::MAX
        ),
        Err(ClockEstimateError::Stale)
    );
}

/// At 3 MHz the true edges are 1,001,333⅓ and 1,001,666⅔ ns.
/// Reject an inward radius, then retry and verify the complete outward hull.
#[test]
fn fractional_edges_require_the_outward_radius() {
    let model = clock(3, 0);
    let estimate = |limit| {
        model.estimate_ui_for_cycle_interval(NOW, DeviceCycle(3_004), DeviceCycle(3_005), limit)
    };
    assert_eq!(estimate(166), Err(ClockEstimateError::Uncertainty));
    let result = estimate(167).unwrap();
    assert_eq!(
        (
            result.earliest_ui_ns,
            result.midpoint_ui_ns,
            result.latest_ui_ns
        ),
        (1_001_333, 1_001_500, 1_001_667)
    );
    assert_eq!(result.uncertainty_ns, 167);
    let replay = model.estimate_at(result.midpoint_ui_ns, 1).unwrap();
    assert_eq!(replay.earliest_cycle, result.earliest_cycle);
    assert_eq!(replay.latest_cycle, result.latest_cycle);
    assert_eq!(replay.boot_id, result.boot_id);
    assert_eq!(replay.latest_probe_id, result.latest_probe_id);
    assert_eq!(replay.accepted_samples, result.accepted_samples);
}

/// A single fractional edge still has a nonempty enclosing integer interval.
/// Bound each extremum and prove that moving it one unit inward loses coverage.
#[test]
fn inverse_bounds_are_tight_for_points_and_spans() {
    for mhz in [1, 3, 7, 240, 900, 2_000, 10_000] {
        let model = clock(mhz, 0);
        for first in 0..=32 {
            for last in first..=32 {
                let result = model
                    .estimate_ui_for_cycle_interval(
                        NOW,
                        DeviceCycle(first),
                        DeviceCycle(last),
                        u64::MAX,
                    )
                    .unwrap();
                let lo = result.earliest_ui_ns;
                let hi = result.latest_ui_ns;
                assert!(lo * mhz <= first * 1_000 && first * 1_000 < (lo + 1) * mhz);
                assert!(last * 1_000 <= hi * mhz && hi * mhz < last * 1_000 + mhz);
                assert_eq!(result.midpoint_ui_ns, lo + (hi - lo) / 2);
                assert_eq!(result.uncertainty_ns, hi - result.midpoint_ui_ns);
            }
        }
    }
}

/// Intersect with nonnegative time before rounding. Reject an upper edge past
/// u64 even if its floor still fits. Preserve the reversed-input rejection.
#[test]
fn inverse_bounds_respect_the_time_domain() {
    let model = clock(2_000, 1);
    let estimate =
        |a, b| model.estimate_ui_for_cycle_interval(NOW, DeviceCycle(a), DeviceCycle(b), u64::MAX);
    assert_eq!(estimate(1, 0), Err(ClockEstimateError::Inconsistent));
    assert_eq!(estimate(0, 0), Err(ClockEstimateError::Range));
    let clipped = estimate(0, 2).unwrap();
    assert_eq!((clipped.earliest_ui_ns, clipped.latest_ui_ns), (0, 1));
    // At 900 MHz the last edge lies 5/9 ns beyond the largest timestamp.
    let edge = DeviceCycle(u64::MAX / 10 * 9 + 5);
    assert_eq!(
        clock(900, 0).estimate_ui_for_cycle_interval(NOW, edge, edge, u64::MAX),
        Err(ClockEstimateError::Range)
    );
}
