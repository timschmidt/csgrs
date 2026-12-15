//! Callback scheduling and runtime queues over delivered exact-time events.

use hypercircuit::{
    BehaviorQueue, CircuitEventAgenda, CircuitEventCause, CircuitEventKind, CircuitEventPhase,
    CircuitEventRequest, CircuitEventTarget, CircuitId, Real, SelectiveEventMailbox,
};

/// Schedule and immediately deliver a behavioral message at the given time.
fn event(agenda: &mut CircuitEventAgenda, time: i64, kind: &str) -> hypercircuit::CircuitEvent {
    agenda
        .schedule(CircuitEventRequest {
            time: Real::from(time),
            phase: CircuitEventPhase::PostSolve,
            source: None,
            target: CircuitEventTarget::Circuit(CircuitId::new("behavior").unwrap()),
            kind: CircuitEventKind::Behavioral {
                kind: kind.into(),
                fields: Default::default(),
            },
            cause: CircuitEventCause::Authored {
                provenance: "behavior-test".into(),
            },
        })
        .unwrap();
    agenda.deliver_next().unwrap()
}

/// Check FIFO order and removal of a matching non-front mailbox item.
#[test]
fn typed_queues_and_selective_receive_preserve_deterministic_order() {
    let mut queue = BehaviorQueue::new();
    queue.put(3_u32);
    queue.put(5_u32);
    assert_eq!(queue.take(), Some(3));
    assert_eq!(queue.take(), Some(5));

    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let first = event(&mut agenda, 0, "first");
    let second = event(&mut agenda, 0, "second");
    let mut mailbox = SelectiveEventMailbox::default();
    mailbox.push(first.clone());
    mailbox.push(second.clone());
    assert_eq!(
        mailbox
            .receive(|candidate| candidate.kind == second.kind)
            .unwrap()
            .id,
        second.id
    );
    assert_eq!(mailbox.receive_target(&first.target, |_| true), Some(first));
    assert!(mailbox.receive(|_| true).is_none());
}

/// Resume once, emit a retained timer and complete the activity.
#[cfg(feature = "behavior-async")]
#[test]
fn cooperative_async_behavior_schedules_retained_timer_events() {
    use hypercircuit::{
        AsyncBehaviorRuntime, AsyncBehaviorStatus, AsyncCircuitBehavior, BehaviorContext,
        BehaviorError, CircuitEvent,
    };

    /// One-shot task that schedules a timer on its own target.
    struct Sleeper;
    impl AsyncCircuitBehavior for Sleeper {
        /// Schedule the wake-up before retiring the task.
        fn resume(
            &mut self,
            _event: &CircuitEvent,
            context: &mut BehaviorContext<'_>,
        ) -> Result<AsyncBehaviorStatus, BehaviorError> {
            context.sleep_until(Real::one(), "wake")?;
            Ok(AsyncBehaviorStatus::Complete)
        }
    }

    let target = CircuitEventTarget::Circuit(CircuitId::new("behavior").unwrap());
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(CircuitEventRequest {
            time: Real::zero(),
            phase: CircuitEventPhase::PostSolve,
            source: None,
            target: target.clone(),
            kind: CircuitEventKind::Timer {
                key: "start".into(),
            },
            cause: CircuitEventCause::Authored {
                provenance: "async-test".into(),
            },
        })
        .unwrap();
    let delivered = agenda.deliver_next().unwrap();
    let mut runtime = AsyncBehaviorRuntime::new();
    runtime.register(target, Sleeper);
    assert!(runtime.dispatch(&delivered, &mut agenda).unwrap());
    assert!(!runtime.dispatch(&delivered, &mut agenda).unwrap());
    assert_eq!(agenda.pending().len(), 1);
    assert_eq!(
        agenda.pending()[0].cause,
        CircuitEventCause::Event(delivered.id)
    );
    assert!(agenda.verify_lifecycle().is_valid());
    assert!(matches!(
        &agenda.pending()[0].kind,
        CircuitEventKind::Timer { key } if key == "wake"
    ));
}

/// The behavioral boundary must preserve a typed agenda failure, including
/// when a delayed callback attempts to schedule in the agenda's past.
#[test]
fn handler_failure_exposes_the_agenda_error() {
    use hypercircuit::{BehaviorContext, CircuitEventAgendaError};
    use std::error::Error;
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let prior = event(&mut agenda, 1, "delayed");
    agenda.advance_time(Real::from(3)).unwrap();
    let before = agenda.clone();
    let mut context = BehaviorContext::new(prior.target, prior.id, prior.time, &mut agenda);
    let error = context.sleep_until(Real::from(2), "missed").unwrap_err();
    assert_eq!(
        error
            .source()
            .and_then(|source| source.downcast_ref::<CircuitEventAgendaError>()),
        Some(&CircuitEventAgendaError::EventInPast)
    );
    assert_eq!(agenda, before);
}

/// A cooperative task may consume a queued delivery when a later event
/// arrives. Relative delays start at the selected event but admission still
/// checks the live clock and links follow-ups to the selected cause.
#[cfg(feature = "behavior-async")]
#[test]
fn queued_callback_keeps_its_time_but_cannot_schedule_in_the_past() {
    use hypercircuit::{
        AsyncBehaviorRuntime, AsyncBehaviorStatus, AsyncCircuitBehavior, BehaviorContext,
        BehaviorError, CircuitEvent, CircuitEventAgendaError,
    };

    /// Defer selection until a replacement task starts accepting events.
    struct Select(
        /// Whether to resume on the earliest available delivery.
        bool,
    );
    impl AsyncCircuitBehavior for Select {
        /// A waiting task leaves every event in the mailbox.
        fn accepts(&self, _: &CircuitEvent) -> bool {
            self.0
        }

        /// Try a missed deadline and then a valid one from the original delivery.
        fn resume(
            &mut self,
            event: &CircuitEvent,
            context: &mut BehaviorContext<'_>,
        ) -> Result<AsyncBehaviorStatus, BehaviorError> {
            assert_eq!(context.time(), &Real::one());
            assert_eq!(event.time, Real::one());
            for delay in [1, 3] {
                let result = context.emit_after(
                    Real::from(delay),
                    CircuitEventPhase::Observation,
                    event.target.clone(),
                    CircuitEventKind::Timer {
                        key: "follow-up".into(),
                    },
                );
                if delay == 1 {
                    assert_eq!(
                        result,
                        Err(BehaviorError::Agenda(CircuitEventAgendaError::EventInPast))
                    );
                } else {
                    result?;
                }
            }
            Ok(AsyncBehaviorStatus::Complete)
        }
    }
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    let mut runtime = AsyncBehaviorRuntime::new();
    let first = event(&mut agenda, 1, "queued");
    runtime.register(first.target.clone(), Select(false));
    assert!(runtime.dispatch(&first, &mut agenda).unwrap());
    let later = event(&mut agenda, 3, "trigger");
    runtime.register(later.target.clone(), Select(true));
    assert!(runtime.dispatch(&later, &mut agenda).unwrap());
    assert_eq!(agenda.pending().len(), 1);
    let timer = agenda.deliver_next().unwrap();
    assert_eq!(timer.time, Real::from(4));
    assert_eq!(timer.cause, CircuitEventCause::Event(first.id));
    assert_eq!(agenda.counters().scheduled, 3);
    assert!(agenda.verify_lifecycle().is_valid());
}
