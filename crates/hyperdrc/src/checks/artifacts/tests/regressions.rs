//! Independent sidecar evidence checks through the public review and diagnostics.

use super::{artifact, messages, production_artifact_readiness};
use crate::checks::{TextArtifactParserKind, text_artifact_parser_diagnostics};

/// A coordinate permits one millimeter suffix. An angle permits one degree
/// suffix. Rejected fields must not contribute collisions or rotation conflicts.
#[test]
fn numbers_keep_their_dimension_and_own_one_suffix() {
    for (x, y, rotation) in [
        ("1deg", "2deg", "90mm"),
        ("1mmmm", "2MMmm", "90degdeg"),
        ("1degmm", "2DEGMM", "90DEGdeg"),
    ] {
        let centroid = artifact(
            "centroid.csv",
            &format!(
                "# units mm\nRef,X,Y,Rotation,Side\nR1,{x},{y},{rotation},Top\nR2,1,2,0,F.Cu\n"
            ),
        );
        let diagnostics =
            text_artifact_parser_diagnostics(&centroid, TextArtifactParserKind::Centroid);
        assert_eq!(diagnostics.len(), 3, "{diagnostics:?}");
        assert!(
            diagnostics
                .iter()
                .all(|d| d.line == Some(3) && d.code == "artifact-table::centroid::invalid-number")
        );
        let bom = artifact(
            "bom.csv",
            &format!("Ref,Qty,MPN,Rotation\nR1,1,P,0\nR2,1,P,{rotation}\n"),
        );
        let findings = production_artifact_readiness(&[bom], &[centroid], &[], &[], &[], &[], &[]);
        let warnings = messages(&findings);
        assert_eq!(
            warnings
                .iter()
                .filter(|s| s.contains("has invalid"))
                .count(),
            4,
            "{warnings:?}"
        );
        assert!(
            !warnings
                .iter()
                .any(|s| s.contains("places multiple") || s.contains("BOM rotation for"))
        );
    }
}

/// Preserve alias equality while retaining differences below one binary64 step.
#[test]
fn mixed_case_suffixes_preserve_exact_thresholds_and_angles() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Height,Rotation\nJ1,1,P,5.00000000000000000001Mm,360dEg\nJ2,1,P,5mm,1/3DeG\n",
    );
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side\nJ1,1/2Mm,2,0,Top\nJ2,0.5,2mM,1081/3Deg,Top\n",
    );
    let diagnostics = text_artifact_parser_diagnostics(&centroid, TextArtifactParserKind::Centroid);
    assert!(diagnostics.is_empty(), "{diagnostics:?}");
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert!(
        !warnings
            .iter()
            .any(|s| s.contains("invalid") || s.contains("BOM rotation for"))
    );
    assert!(
        warnings
            .iter()
            .any(|s| s.contains("multiple references") && s.contains("J1, J2"))
    );
    assert_eq!(
        warnings
            .iter()
            .filter(|s| s.contains("heights above") && s.contains("(J1)"))
            .count(),
        2
    );
}

/// Quantity and rotation require materialization. Signs and a height below one are decidable.
#[test]
fn bom_exhaustion_does_not_discard_decidable_magnitudes() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Height,Unit Cost,Rotation\nJ1,1e1000000000,CON,1e-1000000000mm,1e1000000000,1e1000000000deg\n",
    );
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert!(
        !warnings
            .iter()
            .any(|m| m.contains("unit cost") || m.contains("height"))
    );
    for field in ["quantity", "rotation"] {
        assert!(
            warnings.iter().any(|m| m.contains("BOM row 2")
                && m.contains("unavailable exact")
                && m.contains(field)
                && m.contains("Exhausted")),
            "{field} {warnings:?}"
        );
    }
}

/// Do not infer an approved price from repeated symbols or misplaced grouping.
#[test]
fn price_and_height_cannot_drop_bad_punctuation() {
    let bom = artifact(
        "bom.csv",
        "Ref;Qty;MPN;Unit Cost;Height\nJ1;1;P;$$1;8mmmm\nJ2;1;P;1€2;2mm\nJ3;1;P;1,,0;2\nJ4;1;P;$1,000.05;2\nJ5;1;P;0.02£;2\n",
    );
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert_eq!(
        warnings
            .iter()
            .filter(|s| s.contains("invalid unit cost"))
            .count(),
        3,
        "{warnings:?}"
    );
    assert!(
        warnings
            .iter()
            .any(|s| s.contains("row 2") && s.contains("no valid populated height"))
    );
    assert!(!warnings.iter().any(|s| s.contains("heights above")));
}

/// A header with no records is evidence of an empty table. Omitting the table is different.
#[test]
fn supplied_empty_tables_still_participate_in_reference_comparisons() {
    let bom = artifact("bom.csv", "Ref,Qty,MPN\nR1,1,P\n");
    let centroid = artifact("centroid.csv", "Ref,X,Y,Rotation,Side\n");
    let netlist = artifact("netlist.csv", "Net,Ref,Pin\n");
    let absent =
        production_artifact_readiness(std::slice::from_ref(&bom), &[], &[], &[], &[], &[], &[]);
    assert!(!messages(&absent).iter().any(|s| s.contains("no matching")));
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[netlist],
        &[],
        &[],
        &[],
        &[],
    ));
    for role in ["centroid placement", "netlist pin record"] {
        assert!(
            warnings.contains(&format!("BOM reference R1 has no matching {role}")),
            "{warnings:?}"
        );
    }
}

/// DNP is a known BOM entry for netlist identity, even in an entirely unpopulated BOM.
#[test]
fn known_unfitted_references_are_distinct_from_missing_bom_rows() {
    for extra in ["", "R2,1,RC\n"] {
        let bom = artifact("bom.csv", &format!("Ref,Qty,MPN\nR1,0,DNP\n{extra}"));
        let centroid = artifact(
            "centroid.csv",
            "Ref,X,Y,Rotation,Side\nR1,1,2,3,Top\nR3,2,2,3,Top\n",
        );
        let netlist = artifact("netlist.csv", "Net,Ref,Pin\nSIG,R1,1\nSIG,R3,1\n");
        let warnings = messages(&production_artifact_readiness(
            &[bom],
            &[centroid],
            &[netlist],
            &[],
            &[],
            &[],
            &[],
        ));
        assert!(
            warnings
                .iter()
                .any(|s| s.contains("DNP/DNI") && s.contains("R1"))
        );
        assert!(
            !warnings
                .iter()
                .any(|s| s.contains("R1 has no matching BOM"))
        );
        assert_eq!(
            warnings
                .iter()
                .filter(|s| s.contains("R3 has no matching BOM"))
                .count(),
            2,
            "{warnings:?}"
        );
    }
}

/// An empty or unreleased BOM field carries no value, package or reference identity.
#[test]
fn placeholders_do_not_create_mismatches_or_hide_missing_fields() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint\nR1,,P,TBD,?\nTBD,1,P,10k,0603\n",
    );
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side,Value,Footprint\nR1,1,1,0,Top,10k,0603\n",
    );
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert!(
        warnings
            .iter()
            .any(|s| s.contains("row 2 has no populated quantity"))
    );
    assert!(
        warnings
            .iter()
            .any(|s| s.contains("row 3 has no reference designator"))
    );
    assert!(
        !warnings
            .iter()
            .any(|s| s.contains("reference TBD") || s.contains("for R1 is")),
        "{warnings:?}"
    );
}

/// A missing sibling column cannot silence a conflict in a supplied column.
#[test]
fn part_conflicts_are_independent_of_other_columns() {
    for (field, reason) in [
        ("Value", "values/descriptions"),
        ("Footprint", "footprints/packages"),
    ] {
        let bom = artifact(
            "bom.csv",
            &format!("Ref,Qty,MPN,{field}\nR1,1,P,A\nR2,1,P,B\n"),
        );
        let warnings = messages(&production_artifact_readiness(
            &[bom],
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
        ));
        assert!(
            warnings.contains(&format!("BOM part P is used with multiple {reason}: A, B")),
            "{warnings:?}"
        );
    }
}

/// A padded range and its individual designators must supply identical evidence.
#[test]
fn range_expansion_preserves_numeric_padding() {
    let bom = artifact("bom.csv", "Ref,Qty,MPN\nR009-R011,3,P\n");
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side\nR009,1,0,0,Top\nR010,2,0,0,Top\nR011,3,0,0,Top\n",
    );
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert!(
        !warnings
            .iter()
            .any(|s| s.contains("no matching") || s.contains("quantity")),
        "{warnings:?}"
    );
}

/// A repeated row is one reference, even when two spellings denote the same point.
#[test]
fn repeated_placement_does_not_invent_another_reference() {
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side\nR1,1,2,0,Top\nr1,1.0,2,0,Top\nR2,3,2,0,Top\nR3,3,2,0,Top\nR2,3,2,0,Top\n",
    );
    let warnings = messages(&production_artifact_readiness(
        &[],
        &[centroid],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert!(warnings.iter().any(|s| s.contains("R1 appears in 2 rows")));
    let overlaps = warnings
        .iter()
        .filter(|s| s.contains("places multiple"))
        .collect::<Vec<_>>();
    assert_eq!(overlaps.len(), 1, "{warnings:?}");
    assert!(overlaps[0].ends_with("R2, R3"));
}

/// A stored Windows path must not import a second revision or date
/// when the package is reviewed on a Unix host.
#[test]
fn manifest_tags_sidecar_release_ignores_backslash_parents() {
    let bom = artifact(
        r"revZ_20250101\board_revA_20240229_bom.csv",
        "Ref,Qty,MPN\nR1,1,P\n",
    );
    let findings = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert!(
        !findings
            .iter()
            .any(|s| s.contains("release artifacts mention multiple")),
        "{findings:?}"
    );
}

/// File markers come from the basename and only real Gregorian dates count.
#[test]
fn release_markers_ignore_directories_review_prose_and_invalid_dates() {
    let bom = artifact(
        "/revZ_20250101/board_revA_20240229_bom.csv",
        "Ref,Qty,MPN\nR1,1,P\n",
    );
    for extra in ["20230229", "2024-4-31", "2024-13-01"] {
        let readme = artifact(
            "README.md",
            &format!("Revision A. Engineering review packet. Generated 2024-2-29. {extra}"),
        );
        let warnings = messages(&production_artifact_readiness(
            std::slice::from_ref(&bom),
            &[],
            &[],
            &[readme],
            &[],
            &[],
            &[],
        ));
        assert!(
            !warnings
                .iter()
                .any(|s| s.contains("release artifacts mention multiple")),
            "{warnings:?}"
        );
    }
    let readme = artifact("README.md", "Review and revise drawings.");
    assert!(
        messages(&production_artifact_readiness(
            &[],
            &[],
            &[],
            &[readme],
            &[],
            &[],
            &[]
        ))
        .iter()
        .any(|s| s.contains("does not mention a revision"))
    );
}

/// Repeated spellings of a single setting cannot prove a contradiction.
#[test]
fn order_tokens_respect_boundaries_and_equivalent_layer_spellings() {
    for text in [
        "12-layer stackup, untented vias",
        "4 layer board, 4-layer stackup",
        "11 oz and 2 oz",
        "covered mask, green mask",
    ] {
        let warnings = messages(&production_artifact_readiness(
            &[],
            &[],
            &[],
            &[artifact("README.md", text)],
            &[],
            &[],
            &[],
        ));
        assert!(
            !warnings.iter().any(|s| s.contains("contradictory")),
            "{text}: {warnings:?}"
        );
    }
}

/// An embedded acronym within an unrelated word cannot establish assembly or preflight evidence.
#[test]
fn incidental_substrings_do_not_clear_handoff_warnings() {
    let bom = artifact("bom.csv", "Ref,Qty,MPN\nR1,1,CERAMIC\n");
    let readme = artifact(
        "README.md",
        "HyperDRC generated a plot. Predict quality before the pilot build.",
    );
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[],
        &[],
    ));
    for missing in [
        "EDA DRC/ERC preflight",
        "lot traceability assembly",
        "test or programming handoff assembly",
    ] {
        assert!(
            warnings.iter().any(|s| s.contains(missing)),
            "{missing}: {warnings:?}"
        );
    }
    assert!(
        !warnings
            .iter()
            .any(|s| s.contains("polarized") || s.contains("pin-1-sensitive"))
    );
}

/// Rotation metadata cannot be taken from a free-text polarity marking.
#[test]
fn orientation_mark_is_not_an_angle() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Orientation Mark\nD1,1,LED,Cathode\n",
    );
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert!(
        !warnings
            .iter()
            .any(|s| s.contains("invalid rotation") || s.contains("no populated polarity")),
        "{warnings:?}"
    );
}

/// Net names beginning in NC can still designate ordinary signals.
#[test]
fn no_connect_exceptions_have_a_boundary() {
    let netlist = artifact(
        "netlist.csv",
        "Net,Ref,Pin\nNCLOCK,R1,1\nNC,R2,1\nN/C,R3,1\nNC_4,R4,1\nNC5,R5,1\n",
    );
    let warnings = messages(&production_artifact_readiness(
        &[],
        &[],
        &[netlist],
        &[],
        &[],
        &[],
        &[],
    ));
    assert_eq!(
        warnings
            .iter()
            .filter(|s| s.contains("only one pin"))
            .count(),
        1,
        "{warnings:?}"
    );
    assert!(
        warnings
            .iter()
            .any(|s| s.contains("NCLOCK has only one pin"))
    );
}

/// Preserve the full exponent that previously stalled on a comparison with
/// five. Height and price need only bounds, while keys and counts need values.
#[test]
fn extreme_positive_height_still_requires_a_drawing() {
    for power in ["1000000000", "184467440737095516160"] {
        let bom = artifact(
            "bom.csv",
            &format!(
                "Ref,Qty,MPN,Height,Unit Cost,Rotation\nJ1,1e{power},CON,1e{power}mm,1e{power},1e{power}deg\nJ2,1,CON,-1e{power}mm,-1e{power},0\n"
            ),
        );
        let warnings = messages(&production_artifact_readiness(
            &[bom],
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
        ));
        assert_eq!(
            warnings
                .iter()
                .filter(|m| m.contains("unavailable exact"))
                .count(),
            2,
            "{warnings:?}"
        );
        assert_eq!(
            warnings
                .iter()
                .filter(|m| m.contains("heights above") && m.contains("(J1)"))
                .count(),
            2
        );
        assert!(
            warnings
                .iter()
                .any(|m| m.contains("row 3") && m.contains("no valid populated height"))
        );
        assert!(
            warnings
                .iter()
                .any(|m| m.contains("row 3") && m.contains("invalid unit cost"))
        );
        assert!(
            !warnings
                .iter()
                .any(|m| m.contains("row 2") && m.contains("unit cost"))
        );
    }
}

/// Reusing lowercase fields must keep lifecycle words out of package-class checks.
#[test]
fn lifecycle_cues_only_participate_in_procurement_review() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint,Lifecycle\nR1,1,P,10k,0603,Connector sample\n",
    );
    let warnings = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));
    assert!(warnings.iter().any(|m| m.contains("lot/date-code")));
    assert!(warnings.iter().any(|m| m.contains("procurement review")));
    assert!(
        !warnings.iter().any(|m| m.contains("through-hole")
            || m.contains("height")
            || m.contains("polarized")
            || m.contains("compliance evidence")),
        "{warnings:?}"
    );
}
