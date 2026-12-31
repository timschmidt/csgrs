//! Wavefront incidence in cyclic order. Each slot describes the vertex
//! immediately before its support. Copying the slot carries its branch
//! selector with the start node, even when a child crosses position zero.

use super::*;

/// Start of a tracked intersection of two consecutive moving supports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Junction {
    /// Graph node where tracking of this ordered pair began.
    pub(super) start: usize,
    /// Oriented side selecting a continuation from a contact. With no
    /// hint the tracker uses the start geometry and motion instead.
    pub(super) branch: Option<RealSign>,
}

impl Junction {
    /// Begin a trajectory without prescribing a side of the intersection.
    pub(super) fn at(start: usize) -> Self {
        Self {
            start,
            branch: None,
        }
    }
}

impl ActiveShapePreservingCycle2 {
    /// Resolve an event expressed in registry indices. A stale pair must
    /// not borrow the current predecessor's evidence.
    pub(super) fn junction(&self, (left, right): (usize, usize)) -> Option<Junction> {
        self.junctions
            .get(cyclic_pair_position(self, left, right)?)
            .copied()
    }

    /// Reserve both independent rows for a tentative edge advance. A
    /// preceding global contact may still invalidate the entire trial.
    pub(super) fn trial_copy(&self) -> CurveResult<Self> {
        let supports = require_slots(storage::copy(&self.supports))?;
        let junctions = require_slots(storage::copy(&self.junctions))?;
        check_curve_work()?;
        Ok(Self {
            supports,
            junctions,
        })
    }

    /// Retain an inclusive interval of the old cycle in traversal order.
    /// Only the closing pair is new. It starts at the contact, with its
    /// selected side for a squeeze. A split has no side hint. Both
    /// endpoints must exist and the child needs at least two supports.
    pub(super) fn child(
        &self,
        first: usize,
        last: usize,
        closing: Junction,
    ) -> CurveResult<Result<Self, StraightSkeletonBlocker2>> {
        let n = self.supports.len();
        if first >= n || last >= n || first == last || self.junctions.len() != n {
            return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
        }
        let len = (last + n - first) % n + 1;
        let mut supports = require_slots(workspace(len))?;
        let mut junctions = require_slots(workspace(len))?;
        check_curve_work()?;
        supports.push(self.supports[first]);
        junctions.push(closing);
        for offset in 1..len {
            let index = (first + offset) % n;
            supports.push(self.supports[index]);
            junctions.push(self.junctions[index]);
        }
        Ok(Ok(Self {
            supports,
            junctions,
        }))
    }

    /// Connect two distinct surviving positions. Keep a preexisting
    /// junction intact. A gap requires a collapse at every intervening
    /// position, all at one graph node. The new pair inherits no hint.
    pub(super) fn bridge(
        &self,
        left: usize,
        right: usize,
        events: &[Option<usize>],
    ) -> Result<Junction, StraightSkeletonBlocker2> {
        use StraightSkeletonBlocker2::{DegenerateSimultaneousEvents, InvalidSplitTopology};
        let n = self.supports.len();
        if events.len() != n
            || self.junctions.len() != n
            || left >= n
            || right >= n
            || left == right
            || events[left].is_some()
            || events[right].is_some()
        {
            return Err(InvalidSplitTopology);
        }
        let mut index = (left + 1) % n;
        if index == right {
            return Ok(self.junctions[right]);
        }
        let start = events[index].ok_or(InvalidSplitTopology)?;
        while index != right {
            if events[index].ok_or(InvalidSplitTopology)? != start {
                return Err(DegenerateSimultaneousEvents);
            }
            index = (index + 1) % n;
        }
        Ok(Junction::at(start))
    }

    /// Compact both rows together after checking the removed runs.
    /// Read the old incidence before overwriting each position. The
    /// first survivor checks the wraparound gap before any writes.
    /// The caller discards the trial if a later gap fails.
    pub(super) fn compact(
        &mut self,
        events: &[Option<usize>],
    ) -> Result<(), StraightSkeletonBlocker2> {
        if events.len() != self.supports.len() || self.junctions.len() != events.len() {
            return Err(StraightSkeletonBlocker2::InvalidSplitTopology);
        }
        let Some(mut previous) = events.iter().rposition(Option::is_none) else {
            self.supports.clear();
            self.junctions.clear();
            return Ok(());
        };
        let mut kept = 0;
        for (i, event) in events.iter().enumerate() {
            if event.is_none() {
                if previous != i {
                    self.junctions[kept] = self.bridge(previous, i, events)?;
                }
                self.supports[kept] = self.supports[i];
                kept += 1;
                previous = i;
            }
        }
        self.supports.truncate(kept);
        self.junctions.truncate(if kept < 2 { 0 } else { kept });
        Ok(())
    }
}

#[cfg(test)]
mod tests;
