//! Check exact sidecar keys, column identity and source lines through the public package review.

use hyperdrc::checks::{
    TextArtifact, TextArtifactParserKind, production_artifact_readiness,
    text_artifact_parser_diagnostics,
};

/// Pair the original sidecar name with text without pre-parsing numbers.
fn artifact(path: &str, text: String) -> TextArtifact {
    TextArtifact {
        path: path.to_owned(),
        text,
    }
}

/// Supply uniform placement metadata and a fixed seven-column header for the given rows.
fn centroid(rows: &str) -> TextArtifact {
    artifact(
        "centroid.csv",
        format!(
            "# units mm; origin aux origin; rotation convention clockwise degrees\n\
             Ref,X,Y,Rotation,Side,Value,Footprint\n{rows}"
        ),
    )
}

/// Collect warning text after the package has compared the supplied BOM and placement tables.
fn messages(bom: &[TextArtifact], centroid: &[TextArtifact]) -> Vec<String> {
    production_artifact_readiness(bom, centroid, &[], &[], &[], &[], &[])
        .into_iter()
        .filter_map(hyperdrc::Violation::into_message)
        .collect()
}

/// Vary one axis and side at a time. Exact aliases collide only on the same normalized side.
#[test]
fn placement_identity_preserves_small_differences_and_numeric_aliases() {
    for (left, right, equal) in [
        ("0.000111", "0.000114", false),
        ("1e20", "100000000000000000001", false),
        ("1e-400", "2e-400", false),
        ("-0.00001", "0.00001", false),
        ("0.1", "1/10", true),
        ("+0.0", "-0", true),
        ("1e-9", "0.000000001", true),
        ("1/3", "2/6", true),
        ("0.5mm", "1/2", true),
    ] {
        for axis in [0, 1] {
            for side in ["F.Cu", "Bottom"] {
                let mut a = ["2", "2"];
                let mut b = a;
                a[axis] = left;
                b[axis] = right;
                let rows = format!(
                    "R1,{},{},0,Top,10k,0603\nR2,{},{},0,{side},10k,0603\n",
                    a[0], a[1], b[0], b[1]
                );
                let messages = messages(&[], &[centroid(&rows)]);
                assert_eq!(
                    messages
                        .iter()
                        .any(|m| m.contains("places multiple references")),
                    equal && side == "F.Cu",
                    "axis={axis}, side={side}, left={left}, right={right}: {messages:?}"
                );
            }
        }
    }
}

/// Compare BOM and placement angles modulo a full turn, including negative and fractional inputs.
#[test]
fn rotation_parity_uses_exact_euclidean_remainders() {
    for (left, right, equal) in [
        ("10.00011", "10.00014", false),
        ("0.0001", "360.0002", false),
        ("1e-400", "2e-400", false),
        ("-1e-400", "0", false),
        ("-180", "180", true),
        ("-720", "0", true),
        ("360", "-0", true),
        ("10.00011", "370.00011", true),
        ("1/3", "1081/3", true),
        ("90deg", "450", true),
    ] {
        let bom = artifact(
            "bom.csv",
            format!("Ref,Qty,MPN,Rotation\nR1,1,RC0603,{left}\n"),
        );
        let messages = messages(
            &[bom],
            &[centroid(&format!("R1,0,0,{right},Top,10k,0603\n"))],
        );
        assert_eq!(
            messages.iter().any(|m| m.contains("BOM rotation for R1")),
            !equal,
            "left={left}, right={right}: {messages:?}"
        );
    }
}

/// Keep close but unequal angles distinct for repeated references and polarized packages.
#[test]
fn distinct_close_rotations_reach_duplicate_and_polarized_checks() {
    let messages = messages(
        &[],
        &[centroid(
            "R1,0,0,10.00011,Top,10k,0603\nR1,1,0,10.00014,Top,10k,0603\n",
        )],
    );
    assert!(
        messages
            .iter()
            .any(|m| m.contains("R1 appears with multiple rotations"))
    );
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint,Polarity\n\
         D1,1,LED0603,LED,0603 LED,Cathode mark\n\
         D2,1,LED0603,LED,0603 LED,Cathode mark\n"
            .to_owned(),
    );
    let messages = self::messages(
        &[bom],
        &[centroid(
            "D1,0,0,10.00011,Top,LED,0603 LED\nD2,1,0,10.00014,Top,LED,0603 LED\n",
        )],
    );
    assert!(
        messages
            .iter()
            .any(|m| m.contains("at multiple centroid rotations"))
    );
}

/// Report exhausted exponents at both boundaries and exclude them from duplicate and parity keys.
#[test]
fn exhausted_numbers_are_visible_and_cannot_form_false_matches() {
    for token in ["1e1000000000", "1e-1000000000"] {
        let bom = artifact(
            "bom.csv",
            format!("Ref,Qty,MPN,Rotation\nR1,1,RC0603,{token}\n"),
        );
        let placements = centroid(&format!(
            "R1,{token},0,{token},Top,10k,0603\nR2,{token},0,{token},Top,10k,0603\n"
        ));
        let diagnostics =
            text_artifact_parser_diagnostics(&placements, TextArtifactParserKind::Centroid);
        assert_eq!(diagnostics.len(), 4, "{diagnostics:?}");
        assert!(
            diagnostics.iter().all(
                |d| d.code.ends_with("::number-unavailable") && d.message.contains("Exhausted")
            )
        );
        let messages = messages(&[bom], &[placements]);
        assert_eq!(
            messages
                .iter()
                .filter(|m| m.contains("unavailable exact"))
                .count(),
            5,
            "{messages:?}"
        );
        assert!(!messages.iter().any(|m| m.contains("places multiple references") || m.contains("BOM rotation for")));
    }
}

/// Check that malformed numbers and supported unit suffixes agree across both consumers.
#[test]
fn parser_and_readiness_share_numeric_syntax_and_failure_classes() {
    let placements = centroid("R1,0.5mm,1/2,90deg,Top,10k,0603\nR2,NaN,1/0,bad,Top,10k,0603\n");
    let diagnostics =
        text_artifact_parser_diagnostics(&placements, TextArtifactParserKind::Centroid);
    assert_eq!(diagnostics.len(), 3, "{diagnostics:?}");
    assert!(
        diagnostics
            .iter()
            .all(|d| d.code.ends_with("::invalid-number"))
    );
    let messages = messages(&[], &[placements]);
    assert_eq!(
        messages
            .iter()
            .filter(|m| m.contains("has invalid"))
            .count(),
        3,
        "{messages:?}"
    );
}

/// The reported line includes metadata, blank lines and empty data records.
#[test]
fn table_diagnostics_preserve_physical_lines() {
    let placements = centroid("R1,1,2,0,Top,10k,0603\n\n  # skipped\n,,,,,,\nR2,bad,3,0,Top\n");
    let diagnostics =
        text_artifact_parser_diagnostics(&placements, TextArtifactParserKind::Centroid);
    assert_eq!(diagnostics.len(), 2, "{diagnostics:?}");
    for suffix in ["ragged-row", "invalid-number"] {
        assert!(
            diagnostics.iter().any(|d| d.code.ends_with(suffix)
                && d.source == "centroid.csv"
                && d.line == Some(7)),
            "{diagnostics:?}"
        );
    }
    let bom = artifact(
        "bom.csv",
        "# batch\r\nRef,Qty,MPN\r\n\r\n,1,ABC\r\n".to_owned(),
    );
    let nets = artifact("nets.csv", "Net,Ref,Pin\n# note\n,R2,1\n".to_owned());
    let findings =
        production_artifact_readiness(&[bom], &[placements], &[nets], &[], &[], &[], &[]);
    for expected in [
        "BOM row 4 has no reference",
        "centroid row 7 has invalid x",
        "netlist row 3 has no net",
    ] {
        assert!(
            findings
                .iter()
                .any(|v| v.message().is_some_and(|m| m.contains(expected))),
            "{expected}"
        );
    }
}

/// Neither the leading empty designator nor the trailing empty footprint shifts coordinates.
#[test]
fn tabular_empty_fields_keep_their_columns() {
    let placements = artifact(
        "centroid.tsv",
        "Ref\tX\tY\tRotation\tSide\tValue\tFootprint\n\t1\t2\t90\tTop\t10k\t\n".to_owned(),
    );
    let diagnostics =
        text_artifact_parser_diagnostics(&placements, TextArtifactParserKind::Centroid);
    assert!(diagnostics.is_empty(), "{diagnostics:?}");
    let warnings = messages(&[], &[placements]);
    assert!(
        warnings
            .iter()
            .any(|m| m.contains("centroid row 2 has no reference"))
    );
    assert!(
        !warnings
            .iter()
            .any(|m| m.contains("invalid rotation") || m.contains("invalid side"))
    );
}

/// Quoted punctuation belongs to the header or value, including a doubled quote.
#[test]
fn quoted_header_does_not_choose_the_separator() {
    let placements = artifact("centroid.csv", "Ref;X;Y;Rotation;Side;\"Description, part\"\nR1;1;2;90;Top;\"a;\"\"b\"\"\"\nR2;1;2;0;Top;C\n".to_owned());
    let diagnostics =
        text_artifact_parser_diagnostics(&placements, TextArtifactParserKind::Centroid);
    assert!(diagnostics.is_empty(), "{diagnostics:?}");
    assert!(
        messages(&[], &[placements])
            .iter()
            .any(|m| m.contains("places multiple references"))
    );
}

/// A numeric index and a layer label must never supply missing position data.
#[test]
fn centroid_requires_independent_axis_columns() {
    let missing = artifact(
        "centroid.csv",
        "Ref,Index,Layer,Rotation\nU1,1,Top,0\n".to_owned(),
    );
    let diagnostics = text_artifact_parser_diagnostics(&missing, TextArtifactParserKind::Centroid);
    assert_eq!(diagnostics.len(), 2, "{diagnostics:?}");
    let warnings = messages(&[], &[missing]);
    for axis in ["x", "y"] {
        let expected = format!("no {axis} coordinate column");
        assert!(
            diagnostics
                .iter()
                .any(|d| d.code.ends_with("missing-column") && d.message.contains(&expected))
        );
        assert!(warnings.iter().any(|m| m.contains(&expected)));
    }
}

/// Recover exact placement collisions even with earlier metadata and annotated coordinates.
#[test]
fn centroid_uses_coordinates_before_incidental_letters() {
    for axes in [
        "X,Y",
        "X (mm),Y (mm)",
        "Mid X,Mid Y",
        "Center-X(mm),Center-Y(mm)",
    ] {
        let placements = artifact(
            "centroid.csv",
            format!(
                "Ref,Index,Qty,Layer,{axes},Rotation\nR1,1,3,Top,0.1,2,0\nR2,2,4,Top,1/10,2,90\n"
            ),
        );
        let diagnostics =
            text_artifact_parser_diagnostics(&placements, TextArtifactParserKind::Centroid);
        assert!(diagnostics.is_empty(), "{axes}: {diagnostics:?}");
        let warnings = messages(&[], &[placements]);
        assert!(
            warnings
                .iter()
                .any(|m| m.contains("places multiple references")),
            "{axes}: {warnings:?}"
        );
    }
}

/// A manufacturer's name is shared by different parts and cannot identify an MPN.
#[test]
fn part_identity_does_not_follow_the_first_manufacturer_or_value_column() {
    for (columns, first, second) in [
        ("Manufacturer,MPN,Value", "Acme,RC01,10k", "Acme,RC01,1k"),
        (
            "Value,Manufacturer Part Number,Manufacturer",
            "10k,RC01,Acme",
            "1k,RC01,Acme",
        ),
    ] {
        let bom = artifact(
            "bom.csv",
            format!("Ref,Qty,Footprint,{columns}\nR1,1,0603,{first}\nR2,1,0603,{second}\n"),
        );
        let warnings = messages(&[bom], &[]);
        assert!(
            warnings
                .iter()
                .any(|m| m.contains("BOM part RC01 is used with multiple values")),
            "{columns}: {warnings:?}"
        );
    }
}

/// The two procurement roles must be independently available.
#[test]
fn procurement_columns_do_not_supply_each_other() {
    for (column, value, warning, missing_part) in [
        ("Manufacturer", "Acme", "no part number", true),
        (
            "Manufacturer Part Number",
            "RC01",
            "no manufacturer column",
            false,
        ),
    ] {
        let bom = artifact("bom.csv", format!("Ref,Qty,{column}\nR1,1,{value}\n"));
        let diagnostics = text_artifact_parser_diagnostics(&bom, TextArtifactParserKind::Bom);
        assert_eq!(
            diagnostics
                .iter()
                .any(|d| d.code.ends_with("missing-column") && d.message.contains("part/value")),
            missing_part
        );
        let warnings = messages(&[bom], &[]);
        assert!(
            warnings.iter().any(|m| m.contains(warning)),
            "{column}: {warnings:?}"
        );
    }
}

/// Preserve separated axis words in annotated placement headings.
#[test]
fn coordinate_words_survive_vendor_annotations() {
    for axes in [
        "Placement X,Placement Y",
        "X Coordinate (mm),Y Coordinate (mm)",
    ] {
        let placements = artifact(
            "centroid.csv",
            format!("Ref,{axes},Rotation,Side\nR1,1,2,0,Top\n"),
        );
        let diagnostics =
            text_artifact_parser_diagnostics(&placements, TextArtifactParserKind::Centroid);
        assert!(diagnostics.is_empty(), "{axes}: {diagnostics:?}");
    }
}
