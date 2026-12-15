//! Account for work actually dispatched by the file adapter.
//!
//! A target is a board, layer, pair or batch consumed by a check. A valid
//! board can contain zero features of interest. Testing that board is still
//! work. An empty loop over boards supplies no evidence about any board.
//! Keep applicability separate from matching findings and from geometry
//! uncertainty, which the shared runner detects in the appended findings.

use super::{Check, CheckRunDisposition, Cli, Violation, kicad};

/// Unassigned artwork and gaps in automatic role selection. An explicit
/// pair list defines its own scope even if other layers are present.
#[derive(Default)]
pub(super) struct GerberSelection {
    /// Generic artwork with neither a recognized role nor an individual layer assignment.
    pub(super) unassigned: Vec<usize>,
    /// Some recognized paste lacks a unique same-side copper partner.
    pub(super) paste_gap: bool,
    /// Some recognized mask lacks a unique same-side copper partner.
    pub(super) mask_gap: bool,
    /// Some recognized legend lacks a unique same-side blocker.
    pub(super) silk_gap: bool,
}

impl GerberSelection {
    /// Preserve the selected order. Only generic artwork can stand in for a
    /// missing role in checks that historically accept standalone Gerbers.
    pub(super) fn selected<'a>(
        &'a self,
        indices: &'a [usize],
    ) -> impl ExactSizeIterator<Item = usize> + 'a {
        let targets = if indices.is_empty() {
            &self.unassigned
        } else {
            indices
        };
        targets.iter().copied()
    }

    /// Missing evidence for part of a selection also matters when another
    /// side produced ordinary findings or a clean result.
    fn reason(&self, check: Check) -> Option<&'static str> {
        match check {
            Check::PasteOverhang
            | Check::PasteApertureCoverage
            | Check::PasteApertureRatio
            | Check::ThermalPadPasteWindowpaneReadiness
            | Check::StencilAreaRatioReadiness
            | Check::PasteApertureAspectRatioReadiness
            | Check::TombstonePasteImbalanceReadiness
            | Check::PasteViaExposureReadiness
            | Check::MinimumPasteAperture
            | Check::PasteApertureSpacing
            | Check::PasteMaskAlignment
                if self.paste_gap =>
            {
                Some("paste lacks an unambiguous copper pair. Supply --paste-pair")
            }
            Check::ExposedCopper
            | Check::SolderMaskOpeningCoverage
            | Check::SolderMaskOpeningRatioReadiness
            | Check::SolderMaskAnnularRingReadiness
            | Check::SolderMaskExpansion
            | Check::SolderMaskOverlapClearance
                if self.mask_gap =>
            {
                Some("mask lacks an unambiguous copper pair. Supply --mask-pair")
            }
            Check::SilkscreenOverlap | Check::SilkscreenClearance if self.silk_gap => {
                Some("silkscreen lacks an unambiguous blocker. Supply --silk-pair")
            }
            _ => None,
        }
    }
}

/// Return the first requested name with no feature on a supplied board.
/// BoardModel retains populated layers only, so this cannot distinguish
/// a declared empty layer from a typo or an incomplete import.
pub(super) fn missing_copper_input(
    boards: &[kicad::BoardModel],
    names: &[String],
) -> Option<String> {
    for board in boards {
        for name in names {
            if !board.copper.iter().any(|feature| feature.layer == *name) {
                return Some(format!(
                    "{} has no parsed copper features on requested layer {name}",
                    board.source
                ));
            }
        }
    }
    None
}

/// Borrow the runner's append-only output for one selection.
pub(super) struct FileCheck<'a> {
    /// Shared output, including any findings from earlier selections.
    pub(super) findings: &'a mut Vec<Violation>,
    /// At least one target reached the check, even if it produced no findings.
    evaluated: bool,
    /// Exclude findings from previous selections when detecting direct diagnostics.
    start: usize,
    /// A required partner missing for at least one target in this selection.
    pub(super) missing_input: Option<&'static str>,
}

impl<'a> FileCheck<'a> {
    /// Start a fresh selection without disturbing earlier findings.
    pub(super) fn new(findings: &'a mut Vec<Violation>) -> Self {
        Self {
            start: findings.len(),
            findings,
            evaluated: false,
            missing_input: None,
        }
    }

    /// Count only additions during this selection, including direct diagnostics.
    pub(super) fn finding_count(&self) -> usize {
        self.findings.len() - self.start
    }

    /// Record the result of inspecting a concrete target.
    pub(super) fn record(&mut self, findings: Vec<Violation>) {
        self.record_batch(true, findings);
    }

    /// Some kernels accept empty batches. Preserve any diagnostic they return,
    /// including a geometry refusal, even if there was no comparison to make.
    pub(super) fn record_batch(&mut self, has_target: bool, findings: Vec<Violation>) {
        self.evaluated |= has_target;
        self.findings.extend(findings);
    }

    /// Distinguish a missing carrier from incomplete evidence for a supplied carrier.
    /// The waiver audit has its own finalization after matching.
    pub(super) fn disposition(
        &self,
        check: Check,
        cli: &Cli,
        gerbers: &GerberSelection,
        missing_copper: Option<&str>,
        boards: &[kicad::BoardModel],
    ) -> CheckRunDisposition {
        use CheckRunDisposition::{Executed, NotApplicable, Uncertain};
        if let Some(reason) = missing_copper.or_else(|| gerbers.reason(check)) {
            return Uncertain(reason.into());
        }
        if needs_board_outline(check) && boards.iter().any(|board| board.board_outline.is_none()) {
            return Uncertain("a KiCad board lacks a parsed Edge.Cuts outline".into());
        }
        if let Some(reason) = self.missing_input {
            return Uncertain(reason.into());
        }
        if matches!(
            check,
            Check::BoardEdgeClearance | Check::BoardOutlineCutoutClearance
        ) && !cli.copper_layers.is_empty()
            && cli.board_outline.is_none()
        {
            return Uncertain("Gerber copper clearance requires an outline".into());
        }
        if self.evaluated || self.finding_count() > 0 || check == Check::WaiverGovernance {
            return Executed;
        }
        match check {
            Check::AuthoredKeepoutReadiness
            | Check::AuthoredRoutedSlotReadiness
            | Check::AuthoredComponentReadiness
            | Check::AuthoredFunctionalRoleReadiness => NotApplicable(
                "file-oriented inputs contain no retained native authoring intent".into(),
            ),
            Check::PasteViaExposureReadiness if !cli.paste_pairs.is_empty() => Uncertain(
                "paste layers are available but via exposure requires a KiCad board".into(),
            ),
            Check::SolderMaskBoardEdgeClearance if !cli.mask_layers.is_empty() => {
                Uncertain("mask clearance requires a Gerber outline".into())
            }
            Check::SilkscreenBoardEdgeClearance if !cli.silk_layers.is_empty() => {
                Uncertain("silkscreen clearance requires a Gerber outline".into())
            }
            Check::CopperOverlap => NotApplicable("no pair of distinct Gerber layers".into()),
            Check::StackupReadiness => NotApplicable("no configured stackup".into()),
            Check::NetConstraintReadiness => NotApplicable("no configured net classes".into()),
            Check::ExcellonReadiness => NotApplicable("no Excellon reports".into()),
            Check::DrillTableConsistency => NotApplicable(
                "no Excellon drills to compare with board drills or IPC-D-356 diameters".into(),
            ),
            Check::DrillSpacing => NotApplicable("fewer than two drills in each batch".into()),
            Check::DrillAspectRatio => NotApplicable("no parsed drills".into()),
            Check::CopperBalance | Check::LocalCopperDensityReadiness => {
                NotApplicable("no batch with two selected copper layers".into())
            }
            _ => NotApplicable("no applicable target in the selected inputs".into()),
        }
    }
}

/// These file checks require Edge.Cuts on each supplied KiCad board.
/// Outline sanity and panel-feature diagnostics can report its absence directly.
fn needs_board_outline(check: Check) -> bool {
    matches!(
        check,
        Check::BoardEdgeClearance
            | Check::BoardOutlineCutoutClearance
            | Check::BoardOutlineFragments
            | Check::BoardOutlineSelfIntersectionReadiness
            | Check::BoardOutlineNotchReadiness
            | Check::BoardOutlineDuplicateReadiness
            | Check::BoardOutlineNestingReadiness
            | Check::CastellationIntent
            | Check::CastellationHoleReadiness
            | Check::CastellationPitchReadiness
            | Check::BoardEdgeExposure
            | Check::HighSpeedEdgeReadiness
            | Check::EdgeCopperPullbackReadiness
            | Check::HighVoltageEdgeReadiness
            | Check::EdgeStitchingReadiness
            | Check::GoldFingerEdgeReadiness
            | Check::ComponentEdgeClearanceReadiness
            | Check::ConnectorReturnPathReadiness
            | Check::EsdProtectionReadiness
            | Check::MountingHoleEdgeClearanceReadiness
            | Check::EdgePlatingIntentReadiness
    )
}
