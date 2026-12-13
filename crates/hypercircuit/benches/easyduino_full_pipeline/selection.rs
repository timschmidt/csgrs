//! Workload selection for the full Easyduino benchmark.

use hyperdrc::Check;

/// Portion of the release workflow requested by the benchmark caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Stage {
    /// Build a release report and collect its coverage and blocker summary.
    Release,
    /// Resolve placement and inspect blockers on aggregate layer images.
    Materialize,
    /// Time the release stages and run precisely the selected DRC checks.
    Profile(
        /// Registry entries in execution order. An empty slice means an explicit `none`.
        &'static [Check],
    ),
    /// Time placement, geometry, fabrication, CAM and assembly without per-check DRC profiling.
    Cam,
}

impl Stage {
    /// Resolve stage and check names before any board geometry is materialized.
    pub(super) fn select(stage: Option<&str>, check: Option<&str>) -> Result<Self, String> {
        if stage == Some("profile") {
            let checks = hyperdrc::default_checks();
            return match check {
                None => Ok(Self::Profile(checks)),
                Some("none") => Ok(Self::Profile(&[])),
                Some(name) => checks
                    .iter()
                    .find(|entry| entry.slug() == name)
                    .map(|entry| Self::Profile(std::slice::from_ref(entry)))
                    .ok_or_else(|| format!("unknown EASYDUINO_CHECK {name:?}")),
            };
        }
        let selection = match stage {
            None | Some("release") => Self::Release,
            Some("materialize") => Self::Materialize,
            Some("cam") => Self::Cam,
            Some(name) => return Err(format!("unknown EASYDUINO_STAGE {name:?}")),
        };
        if check.is_some() {
            return Err("EASYDUINO_CHECK requires EASYDUINO_STAGE=profile".into());
        }
        Ok(selection)
    }
}
