//! Stage subdivisions and replacements against immutable model revisions.
//! Validate new boundaries before returning the edited arena. A multi-cut
//! partition also retains the intermediate revisions that own its evidence.

mod attachment;
mod boundary;
mod cut;
mod edge;
mod face;
mod partition;
mod results;
mod surface;
mod surface_loop;
mod transaction;

/// Keep the source trace and descendant identities needed to inspect a cut after validation.
pub use results::*;

impl super::ArenaModel {
    /// Validate edited boundaries in the complete staged arena, then retain
    /// the resulting wire proofs for subsequent edits. All supplied wires
    /// have lost their old proof through a changed path or changed nesting.
    fn revalidate_edited_wires(
        mut self,
        wires: &[super::WireId],
    ) -> Result<Self, super::TopologyEditError> {
        let data = std::sync::Arc::make_mut(&mut self.data);
        for wire in wires {
            data.wires[wire.index()].simplicity_certificate = false;
        }
        let mut validated = self
            .revalidated()
            .map_err(super::TopologyEditError::Validation)?;
        let data = std::sync::Arc::make_mut(&mut validated.data);
        for wire in wires {
            data.wires[wire.index()].simplicity_certificate = true;
        }
        Ok(validated)
    }
}
