//! Exact scheduling, breakpoint admission, lifecycle replay and seeded draw receipts.

#[path = "support/symbolic.rs"]
mod symbolic;

use hypercircuit::{
    CircuitEventAgenda, CircuitEventAgendaError, CircuitEventCause, CircuitEventKind,
    CircuitEventLifecycleAction, CircuitEventPhase, CircuitEventRequest, CircuitEventTarget,
    CircuitId, ExactBreakpointProvider, ExactBreakpointSchedule, LogicValue, Real,
    StochasticStream,
};

/// Build an absolute-time behavioral stimulus addressed to the root.
fn request(time: i64, phase: CircuitEventPhase, label: &str) -> CircuitEventRequest {
    CircuitEventRequest {
        time: Real::from(time),
        phase,
        source: None,
        target: CircuitEventTarget::Circuit(CircuitId::new("root").unwrap()),
        kind: CircuitEventKind::Behavioral {
            kind: label.into(),
            fields: Default::default(),
        },
        cause: CircuitEventCause::Authored {
            provenance: "test".into(),
        },
    }
}

/// An event at the current instant cannot return to an earlier phase.
#[test]
fn delivered_phase_cannot_be_reentered_at_the_same_time() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(request(0, CircuitEventPhase::PostSolve, "current"))
        .unwrap();
    agenda.deliver_next().unwrap();
    assert_eq!(
        agenda
            .schedule(request(0, CircuitEventPhase::Stimulus, "too-late"))
            .unwrap_err(),
        CircuitEventAgendaError::PhaseInPast
    );
    agenda
        .schedule(request(0, CircuitEventPhase::Observation, "allowed"))
        .unwrap();
}

/// A forward advance stops at pending work and makes earlier requests invalid.
#[test]
fn agenda_clock_advancement_cannot_skip_pending_events() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(request(2, CircuitEventPhase::Stimulus, "future"))
        .unwrap();
    agenda.advance_time(Real::one()).unwrap();
    assert_eq!(agenda.time(), &Real::one());
    assert_eq!(
        agenda.advance_time(Real::from(3)).unwrap_err(),
        CircuitEventAgendaError::ClockWouldSkipEvent
    );
    assert_eq!(
        agenda
            .schedule(request(0, CircuitEventPhase::Stimulus, "past"))
            .unwrap_err(),
        CircuitEventAgendaError::EventInPast
    );
}

/// Check lookup strictly after the query time and reject a repeated breakpoint.
#[test]
fn named_breakpoint_schedules_support_trace_and_topology_adapters() {
    let schedule = ExactBreakpointSchedule::new(
        "switch:sw1",
        vec![Real::one(), Real::from(3), Real::from(5)],
    )
    .unwrap();
    assert_eq!(
        schedule.next_breakpoint_after(&Real::from(2)).unwrap(),
        Some(Real::from(3))
    );
    assert!(ExactBreakpointSchedule::new("bad", vec![Real::one(), Real::one()]).is_err());
}

/// Verify time, phase and insertion priority, queue peak and first delivery.
#[test]
fn agenda_orders_by_exact_time_phase_and_stable_sequence() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let late = agenda
        .schedule(request(2, CircuitEventPhase::Stimulus, "late"))
        .unwrap();
    let observation = agenda
        .schedule(request(1, CircuitEventPhase::Observation, "observation"))
        .unwrap();
    let first = agenda
        .schedule(request(1, CircuitEventPhase::Stimulus, "first"))
        .unwrap();
    let second = agenda
        .schedule(request(1, CircuitEventPhase::Stimulus, "second"))
        .unwrap();

    let pending = agenda
        .pending()
        .iter()
        .map(|event| event.id)
        .collect::<Vec<_>>();
    assert_eq!(pending, vec![first, second, observation, late]);
    assert_eq!(agenda.counters().maximum_pending, 4);

    assert_eq!(agenda.deliver_next().unwrap().id, first);
    assert_eq!(agenda.time(), &Real::one());
    assert_eq!(agenda.counters().delivered, 1);
}

/// Check bidirectional replacement evidence and a separate cancellation.
#[test]
fn cancellation_and_rescheduling_retain_lifecycle_evidence() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let obsolete = agenda
        .schedule(request(3, CircuitEventPhase::PostSolve, "obsolete"))
        .unwrap();
    let replacement = agenda
        .reschedule(
            obsolete,
            request(2, CircuitEventPhase::PostSolve, "replacement"),
        )
        .unwrap();
    let canceled = agenda
        .schedule(request(4, CircuitEventPhase::Observation, "canceled"))
        .unwrap();
    agenda.cancel(canceled).unwrap();

    assert_eq!(agenda.pending().len(), 1);
    assert_eq!(agenda.pending()[0].id, replacement);
    assert_eq!(agenda.counters().rescheduled, 1);
    assert_eq!(agenda.counters().canceled, 1);
    assert!(agenda.lifecycle().iter().any(|record| {
        record.event.id == obsolete
            && record.action == CircuitEventLifecycleAction::Rescheduled
            && record.related == Some(replacement)
    }));
    assert!(agenda.lifecycle().iter().any(|record| {
        record.event.id == canceled && record.action == CircuitEventLifecycleAction::Canceled
    }));
    assert!(agenda.verify_lifecycle().is_valid());
}

/// Reject the first inversion without retaining a partial trace.
#[test]
fn invalid_preordered_trace_is_rejected_atomically() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(request(1, CircuitEventPhase::Stimulus, "existing"))
        .unwrap();
    let before = agenda.clone();
    let error = agenda
        .schedule_preordered([
            request(3, CircuitEventPhase::Stimulus, "later"),
            request(2, CircuitEventPhase::Stimulus, "earlier"),
        ])
        .unwrap_err();

    assert_eq!(error, CircuitEventAgendaError::TraceOutOfOrder { index: 1 });
    assert_eq!(agenda, before);
}

/// Merge the trace around an existing event, counting only the bulk requests.
#[test]
fn preordered_fast_path_merges_with_existing_events() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(request(2, CircuitEventPhase::Observation, "existing"))
        .unwrap();
    let ids = agenda
        .schedule_preordered([
            request(1, CircuitEventPhase::Stimulus, "trace-first"),
            request(2, CircuitEventPhase::Topology, "trace-second"),
        ])
        .unwrap();
    assert_eq!(agenda.counters().preordered, 2);
    assert_eq!(agenda.counters().scheduled, 3);
    assert_eq!(agenda.pending()[0].id, ids[0]);
    assert_eq!(agenda.pending()[1].id, ids[1]);
    assert!(agenda.verify_lifecycle().is_valid());
}

/// Repeat an authored transition and a seeded draw in independent states.
#[test]
fn agenda_fingerprints_and_stochastic_draws_are_reproducible() {
    let mut left = CircuitEventAgenda::new(Real::zero());
    let mut right = CircuitEventAgenda::new(Real::zero());
    for agenda in [&mut left, &mut right] {
        agenda
            .schedule(CircuitEventRequest {
                time: Real::one(),
                phase: CircuitEventPhase::Stimulus,
                source: None,
                target: CircuitEventTarget::External("clock".into()),
                kind: CircuitEventKind::DigitalTransition {
                    value: LogicValue::High,
                },
                cause: CircuitEventCause::Authored {
                    provenance: "fixture".into(),
                },
            })
            .unwrap();
    }
    assert_eq!(left.fingerprint(), right.fingerprint());

    let mut first = StochasticStream::new(42);
    let mut second = StochasticStream::new(42);
    let a = first.draw_unit("resistor-tolerance").unwrap();
    let b = second.draw_unit("resistor-tolerance").unwrap();
    assert_eq!(a, b);
    assert_eq!(a.id.get(), 0);
    assert_eq!(first.samples(), &[a]);
    assert!(first.verify().is_ok());
}

/// Agenda input must reconstruct the same future delivery and identity
/// sequence, even when altered values agree between pending and history.
#[cfg(feature = "interchange")]
#[test]
fn agenda_rejects_inconsistent_state_before_execution() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let first = agenda
        .schedule(request(1, CircuitEventPhase::Stimulus, "first"))
        .unwrap();
    agenda
        .schedule(request(2, CircuitEventPhase::Detection, "second"))
        .unwrap();
    let snapshot = serde_json::to_value(&agenda).unwrap();
    let reject = |value, reason| {
        assert!(
            serde_json::from_value::<CircuitEventAgenda>(value).is_err(),
            "accepted {reason}"
        );
    };
    let mut changed = snapshot.clone();
    changed["next_id"] = serde_json::json!(0);
    reject(changed, "identity reuse");
    let mut changed = snapshot.clone();
    changed["pending"][0]["sequence"] = serde_json::json!(9);
    changed["lifecycle"][0]["event"]["sequence"] = serde_json::json!(9);
    reject(changed, "forged sequence");
    let mut changed = snapshot.clone();
    changed["pending"].as_array_mut().unwrap().reverse();
    reject(changed, "pending inversion");
    let mut changed = snapshot;
    changed["now"] = serde_json::to_value(Real::from(2)).unwrap();
    reject(changed, "clock past pending event");

    assert_eq!(agenda.deliver_next().unwrap().id, first);
    let mut changed = serde_json::to_value(&agenda).unwrap();
    changed["last_delivered_phase"] = serde_json::Value::Null;
    reject(changed, "missing completed phase");
    agenda.deliver_next().unwrap();
    let mut changed = serde_json::to_value(&agenda).unwrap();
    changed["lifecycle"].as_array_mut().unwrap().swap(2, 3);
    reject(changed, "out-of-order delivery");
}

/// A same-time advance preserves the completed phase. A forward advance
/// clears it, and restoring the old phase must invalidate the snapshot.
#[cfg(feature = "interchange")]
#[test]
fn replay_binds_the_completed_phase_to_its_delivery_time() {
    #[cfg(feature = "dispatch-trace")]
    let _recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(request(1, CircuitEventPhase::Stimulus, "first"))
        .unwrap();
    agenda.deliver_next().unwrap();
    agenda.advance_time(Real::one()).unwrap();
    let mut snapshot = serde_json::to_value(&agenda).unwrap();
    let phase = serde_json::to_value(CircuitEventPhase::Stimulus).unwrap();
    assert_eq!(snapshot["last_delivered_phase"], phase);
    assert_eq!(
        serde_json::from_value::<CircuitEventAgenda>(snapshot.clone()).unwrap(),
        agenda
    );
    snapshot["last_delivered_phase"] = serde_json::to_value(CircuitEventPhase::Detection).unwrap();
    assert!(serde_json::from_value::<CircuitEventAgenda>(snapshot).is_err());

    agenda.advance_time(Real::from(2)).unwrap();
    let mut advanced = serde_json::to_value(&agenda).unwrap();
    assert_eq!(advanced["last_delivered_phase"], serde_json::Value::Null);
    assert_eq!(
        serde_json::from_value::<CircuitEventAgenda>(advanced.clone()).unwrap(),
        agenda
    );
    advanced["last_delivered_phase"] = phase;
    assert!(serde_json::from_value::<CircuitEventAgenda>(advanced).is_err());
    #[cfg(feature = "dispatch-trace")]
    {
        // All clock comparisons here are rational and need no sign refinement.
        let trace = hyperreal::dispatch_trace::snapshot_trace();
        assert_eq!(trace.path_count("real", "constructor", "one"), 2);
        assert_eq!(trace.path_count("real", "constructor", "rational"), 1);
        assert_eq!(trace.path_count("real", "constructor", "zero"), 1);
        assert_eq!(hyperreal::dispatch_trace::snapshot().len(), 3);
    }
}

/// A later cancellation cannot justify skipping a pending event at the
/// time of delivery. Swapping just these records preserves all counts.
#[cfg(feature = "interchange")]
#[test]
fn delivery_must_not_skip_an_event_canceled_later() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let early = agenda
        .schedule(request(1, CircuitEventPhase::Detection, "early"))
        .unwrap();
    agenda
        .schedule(request(1, CircuitEventPhase::Observation, "late"))
        .unwrap();
    agenda.cancel(early).unwrap();
    agenda.deliver_next().unwrap();
    let mut changed = serde_json::to_value(&agenda).unwrap();
    changed["lifecycle"].as_array_mut().unwrap().swap(2, 3);
    assert!(serde_json::from_value::<CircuitEventAgenda>(changed).is_err());
}

/// Check both reschedule links and the retained cause, including the
/// replacement's pending copy, before accepting a restored agenda.
#[cfg(feature = "interchange")]
#[test]
fn replacement_cause_must_match_its_predecessor() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let old = agenda
        .schedule(request(1, CircuitEventPhase::Detection, "old"))
        .unwrap();
    agenda
        .reschedule(old, request(2, CircuitEventPhase::Detection, "new"))
        .unwrap();
    let mut changed = serde_json::to_value(&agenda).unwrap();
    let cause = changed["lifecycle"][0]["event"]["cause"].clone();
    changed["lifecycle"][2]["event"]["cause"] = cause.clone();
    changed["pending"][0]["cause"] = cause;
    assert!(serde_json::from_value::<CircuitEventAgenda>(changed).is_err());
}

/// Counter replay must be independent of the number it is checking.
/// Preserve a mixed bulk and single agenda and reject a changed tally.
#[cfg(feature = "interchange")]
#[test]
fn replay_counts_only_witnessed_preordered_requests() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(request(1, CircuitEventPhase::Stimulus, "first"))
        .unwrap();
    agenda
        .schedule_preordered([
            request(1, CircuitEventPhase::Stimulus, "second"),
            request(2, CircuitEventPhase::Topology, "last"),
        ])
        .unwrap();
    let mut snapshot = serde_json::to_value(&agenda).unwrap();
    let replay: CircuitEventAgenda = serde_json::from_value(snapshot.clone()).unwrap();
    assert_eq!(replay, agenda);
    assert_eq!(replay.verify_lifecycle().counters.preordered, 2);
    assert_eq!(
        snapshot["preordered_batches"],
        serde_json::json!([{"start":1,"end":3}])
    );
    for ranges in [
        serde_json::json!([]),
        serde_json::json!([{"start":0,"end":1},{"start":0,"end":1}]),
        serde_json::json!([{"start":1,"end":1},{"start":1,"end":3}]),
        serde_json::json!([{"start":2,"end":4}]),
    ] {
        let mut changed = snapshot.clone();
        changed["preordered_batches"] = ranges;
        assert!(serde_json::from_value::<CircuitEventAgenda>(changed).is_err());
    }
    snapshot["counters"]["preordered"] = serde_json::json!(1);
    assert!(serde_json::from_value::<CircuitEventAgenda>(snapshot).is_err());
}

/// A mutated public schedule cannot supply a later breakpoint while
/// hiding an earlier one. Preserve refusal of an undecided adjacent pair.
#[test]
fn breakpoint_lookup_checks_the_retained_sequence() {
    let mut schedule =
        ExactBreakpointSchedule::new("steps", vec![Real::one(), Real::from(2)]).unwrap();
    schedule.times.reverse();
    assert!(schedule.next_breakpoint_after(&Real::zero()).is_err());
    let uncertain = Real::one() + symbolic::symbolic_zero();
    let error =
        ExactBreakpointSchedule::new("steps", vec![Real::one(), uncertain.clone()]).unwrap_err();
    assert!(error.detail.contains("cannot be ordered"));
    schedule.times = vec![Real::one(), uncertain];
    assert!(schedule.next_breakpoint_after(&Real::zero()).is_err());
    schedule.times = vec![Real::one()];
    schedule.provider.clear();
    assert!(schedule.next_breakpoint_after(&Real::zero()).is_err());
}

/// A refused merge or replacement must leave no new IDs, ranges or
/// history behind. A decided retry keeps the next ID and phase order.
#[test]
fn undecided_time_keeps_pending_and_replacement_evidence() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let first = agenda
        .schedule(request(1, CircuitEventPhase::Stimulus, "first"))
        .unwrap();
    let old = agenda
        .schedule(request(3, CircuitEventPhase::Topology, "old"))
        .unwrap();
    let before = agenda.clone();
    let mut tie = request(1, CircuitEventPhase::Topology, "tie");
    tie.time += symbolic::symbolic_zero();
    assert_eq!(
        agenda.schedule_preordered([tie.clone()]),
        Err(CircuitEventAgendaError::IndeterminateTime)
    );
    assert_eq!(agenda, before);
    assert_eq!(
        agenda.reschedule(old, tie),
        Err(CircuitEventAgendaError::IndeterminateTime)
    );
    assert_eq!(agenda, before);
    let next = agenda
        .reschedule(old, request(1, CircuitEventPhase::Topology, "next"))
        .unwrap();
    assert_eq!(next.get(), 2);
    assert_eq!(agenda.deliver_next().unwrap().id, first);
    assert_eq!(agenda.deliver_next().unwrap().id, next);
    agenda.advance_time(Real::from(2)).unwrap();
    assert!(agenda.verify_lifecycle().is_valid());
}

/// Split and merged trace admissions have identical events and counts.
/// Their evidence must distinguish the two different admission histories.
#[test]
fn trace_boundaries_participate_in_fingerprints() {
    let mut whole = CircuitEventAgenda::new(Real::zero());
    let mut separate = whole.clone();
    let trace = [
        request(1, CircuitEventPhase::Stimulus, "one"),
        request(2, CircuitEventPhase::Topology, "two"),
    ];
    whole.schedule_preordered(trace.clone()).unwrap();
    for item in trace {
        separate.schedule_preordered([item]).unwrap();
    }
    assert_eq!(whole.lifecycle(), separate.lifecycle());
    assert_eq!(whole.counters(), separate.counters());
    assert_ne!(whole.fingerprint(), separate.fingerprint());
    for mut agenda in [whole, separate] {
        assert!(agenda.verify_lifecycle().is_valid());
        let before = agenda.clone();
        agenda.schedule_preordered([]).unwrap();
        assert_eq!(agenda, before);
        #[cfg(feature = "interchange")]
        {
            let bytes = serde_json::to_vec(&agenda).unwrap();
            let mut restored: CircuitEventAgenda = serde_json::from_slice(&bytes).unwrap();
            assert_eq!(restored.fingerprint(), agenda.fingerprint());
            while restored.deliver_next().is_some() {}
            assert_eq!(restored.counters().delivered, 2);
            assert!(restored.verify_lifecycle().is_valid());
        }
    }
}

/// Warming a disposable numeric view of a pending timestamp or payload
/// cannot change the event definition used for the run fingerprint.
#[test]
fn agenda_fingerprint_ignores_projection_and_evaluation_caches() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let mut sample = request(2, CircuitEventPhase::Stimulus, "sample");
    sample.kind = CircuitEventKind::SourceOverride {
        value: (Real::e() + Real::one()).sin(),
    };
    agenda.schedule(sample).unwrap();
    let before = agenda.fingerprint();
    assert_eq!(before.algorithm, "fnv1a64-pair-v2");
    let event = agenda.peek().unwrap();
    assert_eq!(event.time.to_f64_lossy(), Some(2.0));
    assert_eq!(before, agenda.fingerprint());
    let CircuitEventKind::SourceOverride { value } = &event.kind else {
        panic!("source override")
    };
    assert!(value.to_f64_lossy().is_some());
    assert!(agenda.verify_lifecycle().is_valid());
    assert_eq!(before, agenda.fingerprint());
}

/// The scale and opaque class alone do not identify the agenda clock.
/// Distinguish different retained sine arguments even for empty histories.
#[test]
fn agenda_fingerprint_includes_the_opaque_clock_recipe() {
    let clock = |n: i64| CircuitEventAgenda::new((Real::e() + Real::from(n)).sin());
    assert_ne!(clock(1).fingerprint(), clock(2).fingerprint());
    assert_eq!(clock(1).fingerprint(), clock(1).fingerprint());
}
