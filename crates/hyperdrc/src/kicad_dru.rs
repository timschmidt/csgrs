//! KiCad custom-rule (`.kicad_dru`) output.
//!
//! This sink intentionally emits a conservative subset of KiCad custom rules.
//! It helps designers catch simple width, clearance, annular-ring, and edge
//! spacing issues earlier in KiCad without pretending to translate every
//! HyperDRC readiness check into KiCad's rule language.

use crate::Scalar;
use crate::config::EffectiveRules;
use hyperreal::Rational;

mod merge;

/// Reason rendering or structural replacement could not safely finish.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum KicadDruError {
    /// A rule threshold could not be represented at KiCad's numeric boundary.
    Threshold {
        /// Name of the generated rule.
        rule: &'static str,
        /// Failed conversion requirement.
        reason: ThresholdFailure,
    },
    /// An enclosing work budget has already denied work.
    BudgetExceeded(
        /// First recorded denial from the shared work scope.
        hypersolve::work_budget::BudgetExceeded,
    ),
    /// The existing rule deck cannot be merged without risking custom content.
    InvalidDeck {
        /// Byte offset of the invalid structure or marker.
        offset: usize,
        /// Structural requirement that failed.
        detail: &'static str,
    },
}

/// Failure to certify a positive millimeter threshold on KiCad's nanometer grid.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThresholdFailure {
    /// An abort request was observed, even if a cached or exact value exists.
    Aborted,
    /// Sign, range, or rounding remains unresolved at the refinement floor.
    Uncertified,
    /// A positive threshold would round to zero and disable the constraint.
    BelowResolution,
    /// The threshold exceeds the signed 32-bit nanometer range.
    OutOfRange,
    /// A rational enclosure endpoint exceeds the conversion resource limit.
    ResourceLimit,
}

impl std::fmt::Display for KicadDruError {
    /// Include the rule, structural byte offset or exhausted work counter.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Threshold { rule, reason } => {
                let detail = match reason {
                    ThresholdFailure::Aborted => "evaluation aborted",
                    ThresholdFailure::Uncertified => {
                        "sign, range, or nanometer rounding uncertified"
                    }
                    ThresholdFailure::BelowResolution => {
                        "positive threshold rounds to zero nanometers"
                    }
                    ThresholdFailure::OutOfRange => "threshold exceeds 2147.483647 mm",
                    ThresholdFailure::ResourceLimit => {
                        "rational enclosure exceeds the conversion limit"
                    }
                };
                write!(f, "cannot export KiCad rule {rule}: {detail}")
            }
            Self::BudgetExceeded(error) => write!(f, "cannot export KiCad rules: {error}"),
            Self::InvalidDeck { offset, detail } => {
                write!(f, "cannot merge KiCad rules at byte {offset}: {detail}")
            }
        }
    }
}

impl std::error::Error for KicadDruError {
    /// Expose the shared work denial without parsing its display text.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::BudgetExceeded(error) => Some(error),
            _ => None,
        }
    }
}

/// Render a KiCad custom-rule file from the resolved HyperDRC rule thresholds.
///
/// This is an explicitly lossy external-format boundary: positive minima are
/// rounded to the nearest nanometer, with exact halfway cases rounded upward.
/// The error is at most half a nanometer. Output uses fixed decimal millimeters
/// with at most six fractional digits. Proven nonpositive minima are omitted.
/// Each emitted constraint has warning severity. The rules cover copper
/// clearance, track width, annular width, silk and edge clearance (both
/// from `clearance`), and hole clearance. The conditions select specific
/// KiCad object types or layers. Keep the full HyperDRC checks for release.
/// Use [`merge_rules_into_kicad_dru`] to retain project rule priority.
///
/// # Errors
///
/// Returns [`KicadDruError`] for aborted or exhausted evaluation, an uncertified
/// sign/range/rounding decision, a positive value rounding to zero, or a value
/// above 2147.483647 mm. Enclosures are refined at computable precisions
/// `0, -16, -40, ...` down to `-256`; endpoint numerators and denominators are
/// limited to 4,000,000 bits. These limits bound this adapter's requests, not
/// all work inside a single underlying approximation. An already exhausted
/// shared work budget also prevents output. Each threshold is checked for
/// cancellation before and after conversion, including exact rational inputs.
/// This is cooperative polling, with no atomic snapshot of all signals.
pub fn rules_to_kicad_dru(rules: &EffectiveRules) -> Result<String, KicadDruError> {
    check_budget()?;
    let mut text = String::new();
    text.push_str("(version 1)\n");
    text.push_str(
        "# Generated by HyperDRC. Review before merging with project-specific KiCad rules.\n",
    );
    text.push_str(
        "# Units are millimeters; minima rounded to the nearest nanometer (ties upward).\n\n",
    );
    push_rule(
        &mut text,
        "hyperdrc-copper-clearance",
        "Copper clearance exported from HyperDRC net_clearance.",
        "clearance",
        &rules.net_clearance,
        "A.Type == 'track' || A.Type == 'via' || A.Type == 'pad'",
    )?;
    push_rule(
        &mut text,
        "hyperdrc-track-width",
        "Minimum copper width exported from HyperDRC min_width.",
        "track_width",
        &rules.min_width,
        "A.Type == 'track'",
    )?;
    push_rule(
        &mut text,
        "hyperdrc-annular-ring",
        "Minimum annular ring exported from HyperDRC annular_ring.",
        "annular_width",
        &rules.annular_ring,
        "A.Type == 'via' || A.Type == 'pad'",
    )?;
    push_rule(
        &mut text,
        "hyperdrc-silk-clearance",
        "Silkscreen clearance exported from HyperDRC clearance.",
        "silk_clearance",
        &rules.clearance,
        "A.Layer == 'F.SilkS' || A.Layer == 'B.SilkS'",
    )?;
    push_rule(
        &mut text,
        "hyperdrc-board-edge-clearance",
        "Copper to board edge clearance exported from HyperDRC clearance.",
        "edge_clearance",
        &rules.clearance,
        "A.Type == 'track' || A.Type == 'via' || A.Type == 'pad' || A.Type == 'zone'",
    )?;
    push_rule(
        &mut text,
        "hyperdrc-hole-clearance",
        "Hole to copper clearance exported from HyperDRC drill_clearance.",
        "hole_clearance",
        &rules.drill_clearance,
        "A.Type == 'via' || A.Type == 'pad'",
    )?;
    check_budget()?;
    Ok(text)
}

/// Merge generated HyperDRC rules into a copy of an existing KiCad rule deck.
///
/// Numeric conversion failures are reported as for [`rules_to_kicad_dru`].
/// KiCad checks later rules first. The generated block goes before the
/// retained rules so matching project constraints take priority, even if
/// they are less restrictive. Custom bytes and relative order are preserved.
/// Newlines may be inserted at the block boundary. A missing version header
/// is supplied. The entire contents of generated blocks, the six literal
/// reserved names and known legacy HyperDRC semicolon comments are replaced.
/// The reserved names start with `hyperdrc-` and end with `copper-clearance`,
/// `track-width`, `annular-ring`, `silk-clearance`, `board-edge-clearance`
/// or `hole-clearance`. Escape spellings do not transfer ownership.
/// Keep project edits outside the markers.
///
/// # Errors
///
/// Unbalanced lists, unterminated strings, misplaced version headers or
/// generated markers and unknown retained semicolon comments return
/// [`KicadDruError::InvalidDeck`]. This checks structure only. It does
/// not interpret constraints or validate arbitrary KiCad expressions.
pub fn merge_rules_into_kicad_dru(
    existing: &str,
    rules: &EffectiveRules,
) -> Result<String, KicadDruError> {
    let generated = rules_to_kicad_dru(rules)?;
    let merged = merge::merge(existing, &generated)?;
    check_budget()?;
    Ok(merged)
}

/// Convert a minimum before appending any rule text. A shared denial has
/// priority over a local conversion failure. Nonpositive minima add nothing.
fn push_rule(
    text: &mut String,
    name: &'static str,
    note: &str,
    constraint: &str,
    min_mm: &Scalar,
    condition: &str,
) -> Result<(), KicadDruError> {
    check_budget()?;
    let cancelled = || {
        min_mm
            .abort_signal()
            .is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Relaxed))
    };
    let formatted = if cancelled() {
        Err(ThresholdFailure::Aborted)
    } else {
        let result = format_mm(min_mm);
        if cancelled() {
            Err(ThresholdFailure::Aborted)
        } else {
            result
        }
    };
    check_budget()?;
    let Some(formatted) =
        formatted.map_err(|reason| KicadDruError::Threshold { rule: name, reason })?
    else {
        return Ok(());
    };
    text.push_str(&format!(
        "(rule \"{name}\"\n  (severity warning)\n  (constraint {constraint} (min {formatted}mm))\n  (condition \"{}\")\n  # {note}\n)\n\n",
        escape_condition(condition)
    ));
    Ok(())
}

/// Propagate a recorded denial. This poll does not charge the enclosing scope.
fn check_budget() -> Result<(), KicadDruError> {
    match hypersolve::work_budget::exhaustion() {
        Some(error) => Err(KicadDruError::BudgetExceeded(error)),
        None => Ok(()),
    }
}

/// Refine the unscaled basis until both exact endpoints agree on omission
/// or on a positive in-range nanometer count. Refuse an unresolved boundary
/// at −256. The endpoint bit limit applies after canonicalization.
fn format_mm(value: &Scalar) -> Result<Option<String>, ThresholdFailure> {
    let zero = Rational::zero();
    let maximum = Rational::fraction(i64::from(i32::MAX), 1_000_000).expect("nonzero denominator");
    let mut precision = 0;
    loop {
        if hypersolve::work_budget::exhaustion().is_some() {
            // The caller reports the concrete shared-budget failure.
            return Err(ThresholdFailure::Uncertified);
        }
        let [lower, upper] = value
            .certified_rational_interval(precision)
            .ok_or(ThresholdFailure::Aborted)?;
        for endpoint in [&lower, &upper] {
            if endpoint.numerator().bits() > 4_000_000 || endpoint.denominator().bits() > 4_000_000
            {
                return Err(ThresholdFailure::ResourceLimit);
            }
        }
        if upper <= zero {
            return Ok(None);
        }
        if lower > maximum {
            return Err(ThresholdFailure::OutOfRange);
        }
        if lower > zero && upper <= maximum {
            let low_nm = rounded_nanometers(&lower)?;
            let high_nm = rounded_nanometers(&upper)?;
            // Rounding is monotone. Equal rounded endpoints certify every
            // value in the enclosure, including a directly represented tie.
            if low_nm == high_nm {
                if low_nm == 0 {
                    return Err(ThresholdFailure::BelowResolution);
                }
                let whole = low_nm / 1_000_000;
                let fraction = low_nm % 1_000_000;
                return Ok(Some(if fraction == 0 {
                    whole.to_string()
                } else {
                    format!("{whole}.{fraction:06}")
                        .trim_end_matches('0')
                        .to_owned()
                }));
            }
        }
        if precision == -256 {
            return Err(ThresholdFailure::Uncertified);
        }
        precision = ((precision * 3) / 2 - 16).max(-256);
    }
}

/// Convert a positive rational millimeter endpoint by adding half a grid
/// unit and truncating. Reject a result outside unsigned 32-bit storage.
fn rounded_nanometers(value: &Rational) -> Result<u32, ThresholdFailure> {
    let shifted =
        value * Rational::new(1_000_000) + Rational::fraction(1, 2).expect("nonzero denominator");
    u32::try_from(shifted.trunc()).map_err(|_| ThresholdFailure::OutOfRange)
}

/// Escape backslashes and double quotes in the fixed one-line conditions.
fn escape_condition(value: &str) -> String {
    value.replace('\\', "\\\\").replace('"', "\\\"")
}

/// Check rule selection, decimal output, ownership and legacy block replacement.
#[cfg(test)]
mod tests {
    use crate::config::{RuleConfig, RuleOverrides, effective_rules};

    use super::{merge_rules_into_kicad_dru, rules_to_kicad_dru};

    /// Pin the version, units and default copper, annular and hole minima.
    #[test]
    fn kicad_dru_contains_core_constraints_with_mm_units() {
        let rules = effective_rules(&RuleConfig::default(), RuleOverrides::default());

        let dru = rules_to_kicad_dru(&rules).unwrap();

        assert!(dru.starts_with("(version 1)"));
        assert!(dru.contains("(rule \"hyperdrc-copper-clearance\""));
        assert!(dru.contains("(constraint clearance (min 0.15mm))"));
        assert!(dru.contains("(constraint track_width (min 0.15mm))"));
        assert!(dru.contains("(constraint annular_width (min 0.15mm))"));
        assert!(dru.contains("(constraint hole_clearance (min 0.25mm))"));
        assert!(dru.contains("Generated by HyperDRC"));
    }

    /// Round an overridden clearance upward while keeping exact grid minima.
    #[test]
    fn kicad_dru_uses_overridden_thresholds() {
        let rules = effective_rules(
            &RuleConfig::default(),
            RuleOverrides {
                net_clearance: Some(crate::scalar::scalar("0.1234567")),
                min_width: Some(crate::scalar::scalar("0.25")),
                annular_ring: Some(crate::scalar::scalar("0.2")),
                drill_clearance: Some(crate::scalar::scalar("0.35")),
                ..RuleOverrides::default()
            },
        );

        let dru = rules_to_kicad_dru(&rules).unwrap();

        assert!(dru.contains("(constraint clearance (min 0.123457mm))"));
        assert!(dru.contains("(constraint track_width (min 0.25mm))"));
        assert!(dru.contains("(constraint annular_width (min 0.2mm))"));
        assert!(dru.contains("(constraint hole_clearance (min 0.35mm))"));
    }

    /// Replace the reserved width rule once and keep the custom rule.
    #[test]
    fn kicad_dru_merges_generated_rules_without_mutating_custom_rules() {
        let rules = effective_rules(&RuleConfig::default(), RuleOverrides::default());
        let existing = "(version 1)\n(rule \"keep-this\"\n  (constraint clearance (min 0.5mm))\n)\n\n(rule \"hyperdrc-track-width\"\n  (constraint track_width (min 0.01mm))\n)\n";

        let merged = merge_rules_into_kicad_dru(existing, &rules).unwrap();

        assert!(merged.contains("(version 1)"));
        assert!(merged.contains("(rule \"keep-this\""));
        assert!(merged.contains("# BEGIN HYPERDRC GENERATED RULES"));
        assert!(merged.contains("(rule \"hyperdrc-copper-clearance\""));
        assert_eq!(merged.matches("(rule \"hyperdrc-track-width\"").count(), 1);
        assert!(merged.contains("# END HYPERDRC GENERATED RULES"));
    }

    /// Remove legacy marker contents while preserving the following project rule.
    #[test]
    fn kicad_dru_replaces_previous_generated_block() {
        let rules = effective_rules(&RuleConfig::default(), RuleOverrides::default());
        let existing = "(version 1)\n; BEGIN HYPERDRC GENERATED RULES\n(rule \"hyperdrc-old\"\n)\n; END HYPERDRC GENERATED RULES\n(rule \"keep-this\"\n)\n";

        let merged = merge_rules_into_kicad_dru(existing, &rules).unwrap();

        assert!(!merged.contains("hyperdrc-old"));
        assert!(merged.contains("(rule \"keep-this\""));
        assert_eq!(
            merged.matches("# BEGIN HYPERDRC GENERATED RULES").count(),
            1
        );
    }
}
