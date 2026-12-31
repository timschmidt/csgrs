//! Immutable published histories and allocation-free release of nested joins.
use super::*;

/// A history and its full-domain certificate share one owner. Both vectors
/// are transferred from the tentative build without copying their elements.
pub(super) struct History {
    /// Each new history shares the preceding stages with the original.
    pub(super) stages: Vec<Shared<Stage>>,
    /// Only an exclusively owned history may surrender its image for release.
    state: State,
}

/// Reuse the space occupied by the final range to link detached histories.
/// A live model never needs a separate pointer for future cleanup.
enum State {
    /// Certified rows, including empty intervals on an empty box.
    Image(
        /// No rows until the tentative history has been evaluated.
        Vec<DyadicInterval>,
    ),
    #[cfg(feature = "taylor-combination")]
    /// This history is now private to the thread releasing the last owner.
    Detached(
        /// Next history waiting to release its stages, if any.
        Option<triomphe::UniqueArc<History>>,
    ),
}

impl History {
    /// Install the stages before computing their full-domain enclosure.
    pub(super) fn new(stages: Vec<Shared<Stage>>) -> Self {
        Self {
            stages,
            state: State::Image(Vec::new()),
        }
    }

    /// Return the enclosure while the caller still owns the model.
    pub(super) fn range(&self) -> &[DyadicInterval] {
        match &self.state {
            State::Image(rows) => rows,
            #[cfg(feature = "taylor-combination")]
            State::Detached(_) => unreachable!("only detached after the final owner releases"),
        }
    }

    /// Keep the certified result without copying or reallocating its rows.
    pub(super) fn set_range(&mut self, range: Vec<DyadicInterval>) {
        self.state = State::Image(range);
    }

    /// Detach the last references to generated operands. A stage may be
    /// shared by different histories, and those histories can also share an
    /// operand. At both levels `into_unique` transfers the final reference
    /// atomically, even if another thread releases a clone concurrently.
    #[cfg(feature = "taylor-combination")]
    fn detach(&mut self, pending: &mut Option<triomphe::UniqueArc<Self>>) {
        for stage in self.stages.drain(..) {
            let Some(stage) = Shared::into_unique(stage) else {
                continue;
            };
            let StageKind::Join {
                operand: TaylorOperand::Polynomial(child),
                ..
            } = triomphe::UniqueArc::into_inner(stage).kind
            else {
                continue;
            };
            if let Some(mut history) = Shared::into_unique(child.history) {
                history.state = State::Detached(pending.take());
                *pending = Some(history);
            }
        }
    }
}

#[cfg(feature = "taylor-combination")]
impl Drop for History {
    /// Link outstanding children through their now-private headers. Each
    /// child drops with an empty stage list and no successor, so neither
    /// stack usage nor new allocations grow with the depth of the join.
    fn drop(&mut self) {
        let mut pending = None;
        self.detach(&mut pending);
        while let Some(mut child) = pending {
            let State::Detached(next) = &mut child.state else {
                unreachable!("only detached histories are queued")
            };
            pending = next.take();
            child.detach(&mut pending);
        }
    }
}
