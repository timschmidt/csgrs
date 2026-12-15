//! Runtime behavioral adapters over retained typed circuit events.
//!
//! Handlers and queues are conveniences, never circuit truth. Every action
//! affecting simulation passes through [`CircuitEventAgenda`] and receives
//! exact ordering, identity, causality, and lifecycle evidence.

use std::collections::{BTreeMap, VecDeque};
use std::fmt::{Display, Formatter};

use crate::{
    CircuitEvent, CircuitEventAgenda, CircuitEventAgendaError, CircuitEventCause, CircuitEventId,
    CircuitEventKind, CircuitEventPhase, CircuitEventRequest, CircuitEventTarget, Real,
};

/// Failure in an external behavioral adapter.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BehaviorError {
    /// Exact event scheduling failed.
    Agenda(
        /// Underlying agenda failure, also available through `Error::source`.
        CircuitEventAgendaError,
    ),
    /// No callback is registered for an event target.
    MissingHandler(
        /// Destination with no registered callback.
        CircuitEventTarget,
    ),
    /// A handler rejected the event with an adapter-defined message.
    Handler(
        /// Message supplied by the rejecting adapter.
        String,
    ),
}

impl Display for BehaviorError {
    /// Preserve the scheduling message or identify the missing handler or rejection.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Agenda(error) => Display::fmt(error, formatter),
            Self::MissingHandler(target) => write!(formatter, "no behavior handler for {target:?}"),
            Self::Handler(detail) => write!(formatter, "behavior handler failed: {detail}"),
        }
    }
}

impl std::error::Error for BehaviorError {
    /// Expose the agenda failure for downcasting. Other variants have no inner error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Agenda(error) => Some(error),
            Self::MissingHandler(_) | Self::Handler(_) => None,
        }
    }
}

impl From<CircuitEventAgendaError> for BehaviorError {
    /// Wrap the scheduling failure without reducing it to diagnostic text.
    fn from(value: CircuitEventAgendaError) -> Self {
        Self::Agenda(value)
    }
}

/// Scheduling access bound to a callback source. The caller supplies the
/// callback identity and time. Cancellation and replacement select any
/// pending ID and do not perform an ownership check.
pub struct BehaviorContext<'a> {
    /// Source attached to emitted events.
    owner: CircuitEventTarget,
    /// Delivered event credited with follow-up emissions.
    cause: CircuitEventId,
    /// Time of the selected event, which may precede the live agenda clock.
    now: Real,
    /// Authoritative clock, phase barrier and pending events.
    agenda: &'a mut CircuitEventAgenda,
}

impl<'a> BehaviorContext<'a> {
    /// Creates a context while dispatching one delivered event.
    pub fn new(
        owner: CircuitEventTarget,
        cause: CircuitEventId,
        now: Real,
        agenda: &'a mut CircuitEventAgenda,
    ) -> Self {
        Self {
            owner,
            cause,
            now,
            agenda,
        }
    }

    /// Returns the exact callback time.
    pub fn time(&self) -> &Real {
        &self.now
    }

    /// Returns the stable component-owned source identity.
    pub fn owner(&self) -> &CircuitEventTarget {
        &self.owner
    }

    /// Emits a causally linked event at an exact absolute time.
    pub fn emit_at(
        &mut self,
        time: Real,
        phase: CircuitEventPhase,
        target: CircuitEventTarget,
        kind: CircuitEventKind,
    ) -> Result<CircuitEventId, BehaviorError> {
        Ok(self.agenda.schedule(CircuitEventRequest {
            time,
            phase,
            source: Some(self.owner.clone()),
            target,
            kind,
            cause: CircuitEventCause::Event(self.cause),
        })?)
    }

    /// Add the signed delay to callback time. Admission uses the current
    /// agenda clock and completed phase, including for delayed callbacks.
    pub fn emit_after(
        &mut self,
        delay: Real,
        phase: CircuitEventPhase,
        target: CircuitEventTarget,
        kind: CircuitEventKind,
    ) -> Result<CircuitEventId, BehaviorError> {
        self.emit_at(self.now.clone() + delay, phase, target, kind)
    }

    /// Schedules a component-owned timer.
    pub fn sleep_until(
        &mut self,
        time: Real,
        key: impl Into<String>,
    ) -> Result<CircuitEventId, BehaviorError> {
        self.emit_at(
            time,
            CircuitEventPhase::PostSolve,
            self.owner.clone(),
            CircuitEventKind::Timer { key: key.into() },
        )
    }

    /// Cancels a pending event through the retained agenda.
    pub fn cancel(&mut self, event: CircuitEventId) -> Result<CircuitEvent, BehaviorError> {
        Ok(self.agenda.cancel(event)?)
    }

    /// Replace a pending event using this callback as the source. The
    /// agenda records the replaced ID as the new cause.
    pub fn reschedule(
        &mut self,
        event: CircuitEventId,
        time: Real,
        phase: CircuitEventPhase,
        target: CircuitEventTarget,
        kind: CircuitEventKind,
    ) -> Result<CircuitEventId, BehaviorError> {
        Ok(self.agenda.reschedule(
            event,
            CircuitEventRequest {
                time,
                phase,
                source: Some(self.owner.clone()),
                target,
                kind,
                cause: CircuitEventCause::Event(self.cause),
            },
        )?)
    }
}

/// Callback adapter for simple component behavior.
pub trait CircuitEventHandler {
    /// Handles one delivered typed event and may schedule retained follow-ups.
    fn on_event(
        &mut self,
        event: &CircuitEvent,
        context: &mut BehaviorContext<'_>,
    ) -> Result<(), BehaviorError>;
}

/// Runtime-only callback registry keyed by stable event target.
#[derive(Default)]
pub struct BehaviorRuntime {
    /// One active callback per destination.
    handlers: BTreeMap<CircuitEventTarget, Box<dyn CircuitEventHandler>>,
}

impl BehaviorRuntime {
    /// Creates an empty runtime.
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers or replaces one target's external callback.
    pub fn register(
        &mut self,
        target: CircuitEventTarget,
        handler: impl CircuitEventHandler + 'static,
    ) {
        self.handlers.insert(target, Box::new(handler));
    }

    /// True when a callback is registered for `target`.
    pub fn has_handler(&self, target: &CircuitEventTarget) -> bool {
        self.handlers.contains_key(target)
    }

    /// Call the handler for the delivered target or return `MissingHandler`.
    /// A callback failure does not roll back agenda mutations it completed.
    pub fn dispatch(
        &mut self,
        event: &CircuitEvent,
        agenda: &mut CircuitEventAgenda,
    ) -> Result<(), BehaviorError> {
        let handler = self
            .handlers
            .get_mut(&event.target)
            .ok_or_else(|| BehaviorError::MissingHandler(event.target.clone()))?;
        let mut context =
            BehaviorContext::new(event.target.clone(), event.id, event.time.clone(), agenda);
        handler.on_event(event, &mut context)
    }

    /// Dispatches when registered and otherwise leaves the retained event observed.
    pub fn dispatch_if_registered(
        &mut self,
        event: &CircuitEvent,
        agenda: &mut CircuitEventAgenda,
    ) -> Result<bool, BehaviorError> {
        if !self.has_handler(&event.target) {
            return Ok(false);
        }
        self.dispatch(event, agenda)?;
        Ok(true)
    }
}

/// Runtime-only FIFO used by cooperating behavioral activities.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct BehaviorQueue<T> {
    /// Unbounded queue with insertion at the back and removal from the front.
    values: VecDeque<T>,
}

impl<T> BehaviorQueue<T> {
    /// Creates an empty queue.
    pub fn new() -> Self {
        Self {
            values: VecDeque::new(),
        }
    }

    /// Adds one value to the queue tail.
    pub fn put(&mut self, value: T) {
        self.values.push_back(value);
    }

    /// Removes one value from the queue head.
    pub fn take(&mut self) -> Option<T> {
        self.values.pop_front()
    }

    /// Returns the number of queued values.
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// True when no values are pending.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }
}

/// Runtime mailbox supporting deterministic selective receive.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SelectiveEventMailbox {
    /// Delivered events still awaiting selection, in arrival order.
    events: VecDeque<CircuitEvent>,
}

impl SelectiveEventMailbox {
    /// Adds one delivered event to the mailbox.
    pub fn push(&mut self, event: CircuitEvent) {
        self.events.push_back(event);
    }

    /// Receives the first event satisfying a deterministic predicate.
    pub fn receive(&mut self, predicate: impl Fn(&CircuitEvent) -> bool) -> Option<CircuitEvent> {
        let index = self.events.iter().position(predicate)?;
        self.events.remove(index)
    }

    /// Receives the first event with matching target and payload predicate.
    pub fn receive_target(
        &mut self,
        target: &CircuitEventTarget,
        predicate: impl Fn(&CircuitEventKind) -> bool,
    ) -> Option<CircuitEvent> {
        self.receive(|event| &event.target == target && predicate(&event.kind))
    }
}

/// Result of cooperatively resuming an optional asynchronous behavior.
#[cfg(feature = "behavior-async")]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AsyncBehaviorStatus {
    /// Resume only when another matching circuit event is delivered.
    Waiting,
    /// The activity has completed and will be removed.
    Complete,
}

/// Runtime-only, cooperatively resumed asynchronous behavior.
///
/// Implementations keep ordinary Rust state between calls. Timers and circuit
/// effects must be emitted through the supplied context, so the retained event
/// agenda remains the sole simulation clock and source of circuit truth.
#[cfg(feature = "behavior-async")]
pub trait AsyncCircuitBehavior {
    /// Selects which target-addressed events may resume this behavior.
    fn accepts(&self, _event: &CircuitEvent) -> bool {
        true
    }

    /// Resumes the behavior for one delivered event.
    fn resume(
        &mut self,
        event: &CircuitEvent,
        context: &mut BehaviorContext<'_>,
    ) -> Result<AsyncBehaviorStatus, BehaviorError>;
}

/// Optional cooperative asynchronous adapter keyed by stable event target.
#[cfg(feature = "behavior-async")]
#[derive(Default)]
pub struct AsyncBehaviorRuntime {
    /// Current activity for each registered destination.
    tasks: BTreeMap<CircuitEventTarget, Box<dyn AsyncCircuitBehavior>>,
    /// Unselected events retained per target until completion.
    mailboxes: BTreeMap<CircuitEventTarget, SelectiveEventMailbox>,
}

#[cfg(feature = "behavior-async")]
impl AsyncBehaviorRuntime {
    /// Creates an empty runtime.
    pub fn new() -> Self {
        Self::default()
    }

    /// Register or replace one activity. Unselected events already in
    /// the target mailbox remain available to the replacement.
    pub fn register(
        &mut self,
        target: CircuitEventTarget,
        task: impl AsyncCircuitBehavior + 'static,
    ) {
        self.tasks.insert(target, Box::new(task));
    }

    /// Return false without queuing for an unregistered target. Otherwise
    /// enqueue the event and resume at most once, using the oldest accepted
    /// event's time and ID. True includes a task still waiting for a match.
    /// Completion discards its mailbox. On failure the selected event stays
    /// consumed and the activity and its remaining mailbox stay registered.
    pub fn dispatch(
        &mut self,
        event: &CircuitEvent,
        agenda: &mut CircuitEventAgenda,
    ) -> Result<bool, BehaviorError> {
        let Some(task) = self.tasks.get_mut(&event.target) else {
            return Ok(false);
        };
        let mailbox = self.mailboxes.entry(event.target.clone()).or_default();
        mailbox.push(event.clone());
        let Some(selected) = mailbox.receive(|candidate| task.accepts(candidate)) else {
            return Ok(true);
        };
        let mut context = BehaviorContext::new(
            event.target.clone(),
            selected.id,
            selected.time.clone(),
            agenda,
        );
        if task.resume(&selected, &mut context)? == AsyncBehaviorStatus::Complete {
            self.tasks.remove(&event.target);
            self.mailboxes.remove(&event.target);
        }
        Ok(true)
    }
}
