//! Keep IPC file axes for fabrication checks and map KiCad exports
//! into each board's axes for registration, annotation and probe checks.

use crate::{
    Scalar,
    ipc356::{self, Ipc356Point, Ipc356Report},
    kicad::BoardModel,
};
use anyhow::{Result, anyhow};
use std::{borrow::Cow, ops::Range, path::PathBuf};

/// One entry per board. `None` marks an unusable explicit origin.
pub(super) type Origins = Vec<Option<[Scalar; 2]>>;

/// All files apply to each board, in input order. Do not retain a full
/// copy of their points per board or mutate parser summaries.
pub(super) struct Points {
    /// Native millimetres in source axes for comparisons with fabrication files.
    pub(super) file: Vec<Ipc356Point>,
    /// Nonempty disjoint slices from files declaring KiCad's CUST 0 scale.
    exported: Vec<Range<usize>>,
    /// Verified origins indexed by board, empty if no registration is needed.
    origins: Vec<[Scalar; 2]>,
}

/// Preserve individual reports and record exactly which accepted rows
/// need registration. Reject an ambiguous frame before publishing any
/// annotations. Parser diagnostics remain available on each report.
pub(super) fn load(
    files: &[PathBuf],
    boards: &[BoardModel],
    origins: Origins,
) -> Result<(Vec<Ipc356Report>, Points)> {
    let mut reports = Vec::with_capacity(files.len());
    let mut file = Vec::new();
    let mut exported = Vec::new();
    for path in files {
        let (report, register) = ipc356::load_input(path)?;
        let start = file.len();
        file.extend_from_slice(&report.points);
        if register && start != file.len() {
            exported.push(start..file.len());
        }
        reports.push(report);
    }
    let origins = if exported.is_empty() {
        Vec::new()
    } else {
        boards
            .iter()
            .zip(origins)
            .map(|(board, origin)| {
                origin.ok_or_else(|| {
                    anyhow!(
                        "invalid or duplicate aux_axis_origin in {} for IPC-D-356 registration",
                        board.source
                    )
                })
            })
            .collect::<Result<_>>()?
    };
    Ok((
        reports,
        Points {
            file,
            exported,
            origins,
        },
    ))
}

impl Points {
    /// Given the original board index, undo KiCad's export translation
    /// and Y reversal exactly. Headerless rows already use board axes.
    /// Borrow the entire input when no conversion is needed.
    pub(super) fn for_board(&self, index: usize) -> Cow<'_, [Ipc356Point]> {
        if self.exported.is_empty() {
            return Cow::Borrowed(&self.file);
        }
        let [x, y] = &self.origins[index];
        let mut points = self.file.clone();
        for range in &self.exported {
            for point in &mut points[range.clone()] {
                point.location = [x + &point.location[0], y - &point.location[1]];
            }
        }
        Cow::Owned(points)
    }
}
