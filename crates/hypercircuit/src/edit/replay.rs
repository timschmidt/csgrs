//! Check that the retained revision chain and the reversible branch agree.
//! Compaction keeps the stacks. A new commit after undo discards a redo
//! branch, so some reports no longer have a matching transaction to inspect.

use super::{
    DesignEdit, DesignEditBatch, DesignHistory, DesignHistoryError, DesignRevision, EditAddress,
    EditReplayReport, ReversibleDesignEdit, SemanticDocument,
};

/// Decode the wire fields before admitting a history. The JSON migration path
/// needs the typed validation error and may have to initialize the v1 log.
#[derive(serde::Deserialize)]
#[serde(rename = "DesignHistory", deny_unknown_fields)]
struct StoredHistory {
    /// Schema family supplied by the writer.
    schema: String,
    /// Revision after any JSON migration.
    version: u32,
    /// Current semantic snapshot against which the revision chain must end.
    document: SemanticDocument,
    /// Lower bound on revisions available for rebasing.
    #[serde(default)]
    replay_base_revision: DesignRevision,
    /// Ordered write sets since the retained lower bound.
    #[serde(default)]
    replay_log: Vec<EditReplayReport>,
    /// Applied transactions in original commit order.
    undo: Vec<ReversibleDesignEdit>,
    /// Reverted transactions in the order they were undone.
    redo: Vec<ReversibleDesignEdit>,
}

/// Move the decoded fields into a candidate. Both readers validate it
/// before publication, after any required initialization of legacy revisions.
pub(super) fn read_history<'de, D: serde::Deserializer<'de>>(
    reader: D,
) -> Result<DesignHistory, D::Error> {
    let fields: StoredHistory = serde::Deserialize::deserialize(reader)?;
    Ok(DesignHistory {
        schema: fields.schema,
        version: fields.version,
        document: fields.document,
        replay_base_revision: fields.replay_base_revision,
        replay_log: fields.replay_log,
        undo: fields.undo,
        redo: fields.redo,
    })
}

impl<'de> serde::Deserialize<'de> for DesignHistory {
    /// Admit a current schema snapshot only after checking document and replay
    /// invariants. Use the JSON loaders for migrations and typed diagnostics.
    fn deserialize<D: serde::Deserializer<'de>>(reader: D) -> Result<Self, D::Error> {
        let history = read_history(reader)?;
        history.validate().map_err(serde::de::Error::custom)?;
        Ok(history)
    }
}

impl EditReplayReport {
    /// Verify one nonempty revision step, including the target for each write.
    fn follows(&self, previous: DesignRevision) -> bool {
        self.from_revision == previous
            && previous.next() == Some(self.to_revision)
            && !self.applied_addresses.is_empty()
            && self.applied_addresses.len() == self.applied_targets.len()
            && self
                .applied_addresses
                .iter()
                .zip(&self.applied_targets)
                .all(|(address, target)| address.target() == *target)
    }

    /// Compare the ordered write set, including duplicate writes. Undo and
    /// redo use fresh revisions, so the original revision is checked separately.
    fn records(&self, batch: &DesignEditBatch) -> bool {
        self.batch == batch.id
            && self.applied_addresses.len() == batch.edits.len()
            && self
                .applied_addresses
                .iter()
                .zip(&batch.edits)
                .all(|(address, edit)| *address == edit.address())
    }
}

impl ReversibleDesignEdit {
    /// Check generation metadata and pair each write with its reverse in
    /// inverse order. Old values and insertion positions require the actual
    /// state at replay time and cannot be inferred from an address.
    fn paired(&self) -> bool {
        let Self { forward, inverse } = self;
        !forward.edits.is_empty()
            && !forward.editor.trim().is_empty()
            && forward.expected_revision.next() == Some(inverse.expected_revision)
            && inverse.id.as_str().strip_prefix("undo/") == Some(forward.id.as_str())
            && inverse.editor.strip_prefix("undo:") == Some(forward.editor.as_str())
            && forward.edits.len() == inverse.edits.len()
            && forward
                .edits
                .iter()
                .zip(inverse.edits.iter().rev())
                .all(|(edit, reverse)| edit.reverses_address_of(reverse))
    }
}

impl DesignEdit {
    /// Insertion and removal share a presence address but must reverse
    /// direction. Each narrower property uses the same setter both ways.
    fn reverses_address_of(&self, other: &Self) -> bool {
        let address = self.address();
        if address != other.address() {
            return false;
        }
        let structural = matches!(
            address,
            EditAddress::NetPresence(_)
                | EditAddress::BusPresence(_)
                | EditAddress::BusSlicePresence(_)
                | EditAddress::CircuitPortPresence(_)
                | EditAddress::RailPresence(_)
                | EditAddress::ModuleParameterPresence(_)
                | EditAddress::SourceStimulusPresence(_)
                | EditAddress::SubcircuitPresence(_)
                | EditAddress::SchematicPresence
                | EditAddress::SchematicSymbolPresence(_)
                | EditAddress::SchematicSymbolLibraryPresence(_)
                | EditAddress::SchematicPortPlacementPresence(_)
                | EditAddress::SchematicWirePresence(_)
                | EditAddress::SchematicLabelPresence(_)
                | EditAddress::SchematicSheetPresence(_)
                | EditAddress::SchematicSheetPortPresence(_)
                | EditAddress::SchematicSheetLinkPresence(_)
                | EditAddress::DeviceModelPresence(_)
                | EditAddress::CircuitInstancePresence(_)
                | EditAddress::PcbPresence(_)
                | EditAddress::LandPatternPresence(_)
                | EditAddress::KeepoutPresence(_)
                | EditAddress::PlacementPresence(_)
                | EditAddress::PlacementConstraintPresence(_)
                | EditAddress::RoutePresence(_)
                | EditAddress::ViaPresence(_)
                | EditAddress::ZonePresence(_)
        );
        structural == (std::mem::discriminant(self) != std::mem::discriminant(other))
    }
}

impl DesignHistory {
    /// Check the log in revision order and the surviving branch in original
    /// commit order. Only the latest replay is guaranteed to be at a stack
    /// tip. Batch IDs may repeat and cannot serve as a revision index.
    pub(super) fn validate_replay(&self) -> Result<(), DesignHistoryError> {
        let mut cursor = self.replay_base_revision;
        for replay in &self.replay_log {
            if !replay.follows(cursor) {
                return Err(DesignHistoryError::InvalidReplayLog);
            }
            cursor = replay.to_revision;
        }
        if cursor != self.document.design_revision {
            return Err(DesignHistoryError::InvalidReplayLog);
        }

        let mut previous = None;
        for entry in self.undo.iter().chain(self.redo.iter().rev()) {
            let from = entry.forward.expected_revision;
            if from >= cursor || previous.is_some_and(|last| last >= from) || !entry.paired() {
                return Err(DesignHistoryError::InvalidReplayLog);
            }
            previous = Some(from);
            if let Some(offset) = from.value().checked_sub(self.replay_base_revision.value()) {
                let index =
                    usize::try_from(offset).map_err(|_| DesignHistoryError::InvalidReplayLog)?;
                if !self
                    .replay_log
                    .get(index)
                    .is_some_and(|step| step.records(&entry.forward))
                {
                    return Err(DesignHistoryError::InvalidReplayLog);
                }
            }
        }
        if let Some(last) = self.replay_log.last()
            && !self
                .undo
                .last()
                .is_some_and(|entry| last.records(&entry.forward))
            && !self
                .redo
                .last()
                .is_some_and(|entry| last.records(&entry.inverse))
        {
            return Err(DesignHistoryError::InvalidReplayLog);
        }
        Ok(())
    }
}
