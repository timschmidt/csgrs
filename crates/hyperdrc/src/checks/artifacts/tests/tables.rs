//! Reference expansion, release identity, placement and connectivity checks.

use super::*;

/// Read semicolon BOM rows and a whitespace placement listing in one package.
#[test]
fn artifact_tables_accept_semicolon_and_whitespace_delimited_sidecars() {
    let bom = artifact(
        "widget_bom.csv",
        "Reference;Quantity;MPN;Value;Footprint;Manufacturer;Supplier;Lifecycle;Approved Alternate\nR1;1;RC0603;10k;0603;Yageo;SKU-R;Active;ALT-R\n",
    );
    let centroid = artifact(
        "widget_pick_place.pos",
        "Ref X Y Rotation Side Value Footprint\nR1 10.0 20.0 90 Top 10k 0603\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("header has no")),
        "unexpected header parse warning: {messages:?}"
    );
    assert!(!messages.iter().any(|message| message.contains("invalid x")
        || message.contains("invalid y")
        || message.contains("invalid rotation")));
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("artifact extension")
                || message.contains("artifact filename"))
    );
}

/// Keep both conflicting basename revisions and distinct generated dates visible.
#[test]
fn artifact_release_markers_report_revision_and_date_mismatches() {
    let bom = artifact(
        "widget_revA_20260501_bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R\n",
    );
    let centroid = artifact(
        "widget_revB_20260502_centroid.csv",
        "Ref,X,Y,Rotation,Side\nR1,10.0,20.0,90,Top\n",
    );
    let readme = artifact(
        "README.md",
        "Revision A release package generated 2026-05-01. Fabrication stackup 2 layer, \
         thickness 1.6mm, copper weight 1 oz, ENIG finish, soldermask green, no impedance, \
         no panelization, tented vias, no edge plating, no castellation. DRC/ERC passed, \
         zones refilled, outputs generated, Gerber viewer checked, HyperDRC reviewed, \
         no waivers, archive created. Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let violations =
        production_artifact_readiness(&[bom], &[centroid], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple revision markers")
                && message.contains("revA")
                && message.contains("revB"))
    );
    assert!(messages.iter().any(|message| {
        message.contains("multiple generated/release dates")
            && message.contains("2026-05-01")
            && message.contains("2026-05-02")
    }));
}

/// Compare quantities with expanded designators, retaining malformed and unfitted cases.
#[test]
fn bom_readiness_checks_quantity_against_grouped_references() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN\n\"R1 R2\",1,RC0603\nC1,bad,CC0603\nD1,0,DNP\nD2,1,DNI\n\"U1-U3\",3,MCU\n",
    );

    let violations = production_artifact_readiness(&[bom], &[], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("quantity 1 does not match 2"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("invalid quantity"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("quantity 0"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("nonzero quantity 1"))
    );
    assert!(!messages.iter().any(|message| message.contains("U1-U3")));
}

/// Expand mixed separator groups and omit unfitted parts from required placements.
#[test]
fn bom_readiness_expands_common_reference_groups_and_skips_dnp_parity() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\n\"r1,r2 r3;R4|R5\",5,RC0603,10k,0603,Yageo,DistA,Active,RC0603_ALT\nD1,0,DNP,,,,,,\n",
    );
    let centroid = artifact(
        "centroid.csv",
        "# units mm; origin aux origin; rotation convention clockwise degrees\nRef,X,Y,Rotation,Side\nR1,0,0,0,Top\nR2,1,0,0,Top\nR3,2,0,0,Top\nR4,3,0,0,Top\nR5,4,0,0,Top\n",
    );

    assert!(production_artifact_readiness(&[bom], &[centroid], &[], &[], &[], &[], &[]).is_empty());
}

/// A placed DNP entry must get a population warning while remaining a known BOM row.
#[test]
fn bom_dnp_references_are_reported_when_still_placed() {
    let bom = artifact("bom.csv", "Reference,Quantity,MPN\nR1,1,RC0603\nD1,0,DNP\n");
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side\nR1,0,0,0,Top\nD1,2,0,0,Top\n",
    );

    let violations = production_artifact_readiness(&[bom], &[centroid], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("DNP/DNI") && message.contains("D1"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("D1 has no matching BOM"))
    );
}

/// Check fitted flags against zero and nonzero quantities and catch a blank reference.
#[test]
fn bom_population_columns_and_zero_quantity_rows_are_checked() {
    let bom = artifact(
        "widget_bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Fitted\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R,Yes\nC1,0,CC0603,100nF,0603,Murata,SKU-C,Active,ALT-C,Yes\nD1,2,LED0603,LED,0603 LED,LiteOn,SKU-D,Active,ALT-D,No\n,1,MCU,QFN,QFN32,Vendor,SKU-U,Active,ALT-U,Yes\n",
    );

    let violations = production_artifact_readiness(&[bom], &[], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("zero quantity")
                && message.contains("not marked DNP/DNI"))
    );
    assert!(messages.iter().any(
        |message| message.contains("marked DNP/DNI") && message.contains("nonzero quantity 2")
    ));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no reference designator"))
    );
}

/// Distinguish missing and malformed prices while exempting unfitted parts.
#[test]
fn bom_readiness_validates_optional_unit_cost_cells_when_present() {
    let bom = artifact(
        "widget_bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Unit Cost\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R,$0.01\nC1,1,CC0603,100nF,0603,Murata,SKU-C,Active,ALT-C,TBD\nU1,1,MCU,QFN,QFN32,Vendor,SKU-U,Active,ALT-U,not-a-price\nD1,0,DNP,,,,,,,\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));

    assert!(
        messages
            .iter()
            .any(|message| message.contains("no populated unit cost"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("invalid unit cost/price"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("BOM row 5") && message.contains("unit cost")),
        "DNP rows should not require pricing: {messages:?}"
    );
}

/// Apply traceability and source review to sensitive parts without flagging the passive row.
#[test]
fn bom_readiness_reports_traceability_compliance_and_source_control_gaps() {
    let bom = artifact(
        "widget_bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Traceability,Compliance,Source Control\nU1,1,MCU123,MCU,QFN32,Vendor,SKU-U,Active,ALT-U,,,\nJ1,1,CONN123,USB connector,USB-C,Vendor,SKU-J,Active,ALT-J,,,\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R,,,\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));

    assert!(
        messages
            .iter()
            .any(|message| message.contains("traceability note"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("compliance evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("source-control evidence"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("BOM row 4 likely needs")),
        "passive row should not trigger advanced procurement handoff warnings: {messages:?}"
    );
}

/// Name both assembly options when variant handling is missing.
#[test]
fn bom_variant_columns_require_readme_variant_handoff_when_multiple_variants_exist() {
    let bom = artifact(
        "widget_bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Build Variant\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R,Prototype\nR2,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R,Production\n",
    );
    let readme = artifact(
        "README.md",
        "Revision R. Fabrication package. Stackup 2 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. DRC/ERC passed, zones refilled, outputs generated, Gerber viewer checked, \
         HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[],
        &[],
    ));

    assert!(
        messages.iter().any(|message| {
            message.contains("multiple assembly/build variants")
                && message.contains("PROTOTYPE")
                && message.contains("PRODUCTION")
        }),
        "missing variant warning in {messages:?}"
    );
}

/// Accept explicit instructions for selecting the build option.
#[test]
fn bom_variant_columns_accept_explicit_readme_variant_handoff() {
    let bom = artifact(
        "widget_bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Build Variant\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R,Prototype\nR2,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R,Production\n",
    );
    let readme = artifact(
        "README.md",
        "Revision S. Fabrication package. Stackup 2 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. Assembly variant handling: build Prototype or Production as selected by PO. \
         DRC/ERC passed, zones refilled, outputs generated, Gerber viewer checked, HyperDRC reviewed, \
         no waivers, archive created. Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("multiple assembly/build variants")),
        "explicit variant handoff should suppress warning: {messages:?}"
    );
}

/// Warn on unusual designators in each of the three table roles.
#[test]
fn artifact_reference_designators_are_validated() {
    let bom = artifact("bom.csv", "Reference,Quantity,MPN\nMOUNT,1,hardware\n");
    let centroid = artifact("centroid.csv", "Ref,X,Y,Rotation,Side\nBAD,0,0,0,Top\n");
    let netlist = artifact("netlist.csv", "Net,Ref,Pin\nGND,fixture,1\n");

    let violations =
        production_artifact_readiness(&[bom], &[centroid], &[netlist], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert_eq!(
        messages
            .iter()
            .filter(|message| message.contains("unusual reference designator"))
            .count(),
        3
    );
}

/// Check invalid fields, repeated rows and exact coordinate collisions on face aliases.
#[test]
fn centroid_readiness_reports_bad_columns_values_sides_and_duplicates() {
    let centroid = artifact(
        "centroid.csv",
        "Ref,Mid X,Mid Y,Rot,Layer\nU1,not-a-number,2.0,90,Top\nU1,1.0,2.0,bad,Inner\nU2,1.0,2.0,720,Top\nR1,5.0,6.0,0,Top\nR2,5.00001,6.00001,90,F.Cu\nR3,5,6,90,F.Cu\n",
    );

    let violations = production_artifact_readiness(&[], &[centroid], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(messages.iter().any(|message| message.contains("invalid x")));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("invalid rotation"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("invalid side"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("U1 appears"))
    );
    assert!(messages.iter().any(|message| message.contains("-360..360")));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple references")
                && message.contains("R1, R3")
                && !message.contains("R2"))
    );
}

/// Recognize KiCad, Altium and JLCPCB position headings and side conventions.
#[test]
fn centroid_readiness_accepts_common_eda_placement_schemas() {
    let cases = [
        artifact(
            "board_kicad.pos",
            "## Unit = mm, Angle = deg, Origin = drill/place-file origin\nRef Val Package PosX PosY Rot Side\nR1 10k R_0603 10.0 20.0 90 top\nC1 100n C_0603 12.5 22.0 0 bottom\n",
        ),
        artifact(
            "board_altium_centroid.csv",
            "# units mm; origin board origin; rotation convention clockwise degrees\nDesignator,Center-X(mm),Center-Y(mm),Rotation,Layer,Comment,Footprint\nR1,10.0,20.0,90,TopLayer,10k,R_0603\nC1,12.5,22.0,0,BottomLayer,100n,C_0603\n",
        ),
        artifact(
            "board_jlcpcb_cpl.csv",
            "# units mm; origin auxiliary origin; rotation convention clockwise degrees\nDesignator,Mid X,Mid Y,Layer,Rotation\nR1,10.0,20.0,Top,90\nC1,12.5,22.0,Bottom,0\n",
        ),
    ];

    for centroid in cases {
        let messages = messages(&production_artifact_readiness(
            &[],
            &[centroid],
            &[],
            &[],
            &[],
            &[],
            &[],
        ));

        assert!(
            !messages
                .iter()
                .any(|message| message.contains("centroid header has no")),
            "unexpected missing-column warning: {messages:?}"
        );
        assert!(
            !messages
                .iter()
                .any(|message| message.contains("invalid side")),
            "unexpected side warning: {messages:?}"
        );
        assert!(
            !messages
                .iter()
                .any(|message| message.contains("invalid rotation")),
            "unexpected rotation warning: {messages:?}"
        );
    }
}

/// Large coordinates on either axis prompt unit and origin review.
#[test]
fn centroid_readiness_reports_unusually_large_coordinates() {
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side\nU1,10000,25,0,Top\nU2,25,-6000,90,Bottom\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
        &[centroid],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));

    assert!(messages.iter().any(|message| {
        message.contains("x coordinate")
            && message.contains("unusually large")
            && message.contains("units")
    }));
    assert!(messages.iter().any(|message| {
        message.contains("y coordinate")
            && message.contains("unusually large")
            && message.contains("origin")
    }));
}

/// Request units, origin and rotation convention independently.
#[test]
fn centroid_readiness_requires_units_origin_and_rotation_convention() {
    let centroid = artifact("centroid.csv", "Ref,X,Y,Rotation,Side\nU1,10,20,90,Top\n");

    let messages = messages(&production_artifact_readiness(
        &[],
        &[centroid],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));

    assert!(
        messages
            .iter()
            .any(|message| message.contains("does not state placement units"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("does not state placement origin"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("does not state rotation convention"))
    );
}

/// Unreleased references and metadata cannot generate conflicting placement keys.
#[test]
fn centroid_readiness_treats_placeholder_reference_and_metadata_as_missing() {
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side,Value,Footprint\nTBD,0,0,0,Top,TBD,unknown\nR1,1,1,0,Top,10k,0603\nR1,2,2,90,Top,N/A,?\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
        &[centroid],
        &[],
        &[],
        &[],
        &[],
        &[],
    ));

    assert!(
        messages
            .iter()
            .any(|message| message.contains("centroid row 2 has no reference"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("multiple values")
                || message.contains("multiple footprints")),
        "placeholder centroid metadata should not create conflict warnings: {messages:?}"
    );
}

/// Separate invalid side labels, a genuine face mismatch and missing bottom-side instructions.
#[test]
fn bom_centroid_side_parity_and_bottom_side_handoff_are_checked() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Side\nR1,1,RC0603,10k,0603,Yageo,DistA,Active,ALT1,Top\nC1,1,CC0603,100nF,0603,Murata,DistB,Active,ALT2,Top\nU1,1,MCU,QFN,QFN32,Vendor,DistC,Active,ALT3,Middle\n",
    );
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side\nR1,0,0,0,Top\nC1,3,0,0,Bottom\nU1,6,0,0,Top\n",
    );
    let readme = artifact(
        "README.md",
        "Revision G. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, panelization none, tented vias, \
         no edge plating, no castellation. DRC/ERC passed, zones refilled, outputs generated, \
         Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity \
         reviewed. Test fixture handoff complete.\n",
    );

    let violations =
        production_artifact_readiness(&[bom], &[centroid], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("invalid assembly side"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("BOM places C1 on top")
                && message.contains("centroid places it on bottom"))
    );
    assert!(messages.iter().any(
        |message| message.contains("bottom-side placements") && message.contains("README")
    ));
}

/// BOM evidence alone can trigger double-sided assembly review.
#[test]
fn bom_bottom_side_data_triggers_double_sided_handoff_review() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Side\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R,Bottom\n",
    );
    let readme = artifact(
        "README.md",
        "Revision N. Fabrication package. Stackup 2 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. DRC/ERC passed, zones refilled, outputs generated, Gerber viewer checked, \
         HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[],
        &[],
    ));

    assert!(messages.iter().any(|message| {
        message.contains("bottom-side placements")
            && message.contains("README")
            && message.contains("double-sided")
    }));
}

/// Compare value and footprint independently and identify equivalent signed half-turns.
#[test]
fn bom_centroid_value_package_and_rotation_parity_are_checked_when_available() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Side,Rotation\nR1,1,RC0603,10k,0603,Yageo,DistA,Active,ALT1,Top,90\nC1,1,CC0603,100nF,0603,Murata,DistB,Active,ALT2,Top,180\n",
    );
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side,Value,Footprint\nR1,0,0,0,Top,1k,0402\nC1,3,0,-180,Top,100nF,0603\n",
    );

    let violations = production_artifact_readiness(&[bom], &[centroid], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(messages.iter().any(|message| {
        message.contains("BOM value/description for R1 is 10K")
            && message.contains("centroid value/description is 1K")
    }));
    assert!(messages.iter().any(|message| {
        message.contains("BOM footprint/package for R1 is 0603")
            && message.contains("centroid footprint/package is 0402")
    }));
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("BOM value/description for C1"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("BOM rotation for R1 is 90,")
                && message.ends_with("centroid rotation is 0"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("BOM rotation for C1"))
    );
}

/// Flag two like polarized packages with different centroid angles.
#[test]
fn bom_centroid_polarized_orientation_consistency_is_checked() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nD1,1,LED0603,LED,0603 LED,LiteOn,DistA,Active,ALT1,Cathode mark,1,0.8mm\nD2,1,LED0603,LED,0603 LED,LiteOn,DistA,Active,ALT1,Cathode mark,1,0.8mm\n",
    );
    let centroid = artifact(
        "centroid.csv",
        "# units mm; origin aux origin; rotation convention clockwise degrees\nRef,X,Y,Rotation,Side,Value,Footprint\nD1,0,0,0,Top,LED,0603 LED\nD2,3,0,180,Top,LED,0603 LED\n",
    );
    let readme = artifact(
        "README.md",
        "Revision D package. Stackup: 2 layer, 1.6mm board thickness, 1 oz copper weight. \
         Finish: ENIG. Soldermask: green. Controlled impedance: no impedance. Panelization: no panel. \
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation. \
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer. \
         HyperDRC reviewed with no waivers. Submitted package archived. Assembly: pin-1 and polarity reviewed. \
         Test fixture handoff complete. First article approval required. Acceptance criteria: pass/fail inspection. \
         Lot traceability retained.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(messages.iter().any(|message| {
        message.contains("same-package group value=LED package=0603 LED")
            && message.contains("multiple centroid rotations")
            && message.contains("D1")
            && message.contains("D2")
    }));
}

/// Identical angles in one polarized group need no orientation discrepancy warning.
#[test]
fn bom_centroid_polarized_orientation_consistency_accepts_matching_rotations() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nD1,1,LED0603,LED,0603 LED,LiteOn,DistA,Active,ALT1,Cathode mark,1,0.8mm\nD2,1,LED0603,LED,0603 LED,LiteOn,DistA,Active,ALT1,Cathode mark,1,0.8mm\n",
    );
    let centroid = artifact(
        "centroid.csv",
        "# units mm; origin aux origin; rotation convention clockwise degrees\nRef,X,Y,Rotation,Side,Value,Footprint\nD1,0,0,90,Top,LED,0603 LED\nD2,3,0,90,Top,LED,0603 LED\n",
    );
    let readme = artifact(
        "README.md",
        "Revision D package. Stackup: 2 layer, 1.6mm board thickness, 1 oz copper weight. \
         Finish: ENIG. Soldermask: green. Controlled impedance: no impedance. Panelization: no panel. \
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation. \
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer. \
         HyperDRC reviewed with no waivers. Submitted package archived. Assembly: pin-1 and polarity reviewed. \
         Test fixture handoff complete. First article approval required. Acceptance criteria: pass/fail inspection. \
         Lot traceability retained.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("same-package group value=LED package=0603 LED")),
        "matching polarized rotations should not create orientation parity warnings: {messages:?}"
    );
}

/// Keep every disagreement when a repeated placement changes value, footprint and angle.
#[test]
fn centroid_readiness_reports_conflicting_value_package_and_rotation_metadata() {
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side,Value,Footprint\nR1,0,0,0,Top,10k,0603\nR1,1,0,90,Top,1k,0402\n",
    );

    let violations = production_artifact_readiness(&[], &[centroid], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple values") && message.contains("R1"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple footprints") && message.contains("R1"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple rotations") && message.contains("R1"))
    );
}

/// Report missing references in each direction between the two tables.
#[test]
fn bom_centroid_reference_parity_is_checked_bidirectionally() {
    let bom = artifact("bom.csv", "Ref,Qty,MPN\nR1,1,RC0603\nC1,1,CC0603\n");
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side\nR1,1.0,2.0,90,Top\nU1,3.0,4.0,0,Bottom\n",
    );

    let violations = production_artifact_readiness(&[bom], &[centroid], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(messages.iter().any(|message| message.contains("C1")));
    assert!(messages.iter().any(|message| message.contains("U1")));
}

/// Separate duplicate pins, conflicts, incomplete triples and intentional no-connects.
#[test]
fn netlist_readiness_reports_missing_columns_empty_rows_and_pin_conflicts() {
    let netlist = artifact(
        "netlist.csv",
        "Net,Reference,Pin\nGND,U1,1\n3V3,U1,1\nGND,U4,1\nGND,U4,1\n,U2,2\nSIG,,3\nGPIO,U3,\nONEPIN,U5,1\nNC,U6,1\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[netlist], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple nets"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("repeats U4.1"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("ONEPIN") && message.contains("only one pin"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("NC") && message.contains("only one pin"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no net name"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no reference"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no pin/pad"))
    );
}

/// Unreleased connectivity fields cannot create a multiple-net assignment.
#[test]
fn netlist_readiness_treats_placeholder_cells_as_missing() {
    let netlist = artifact(
        "netlist.csv",
        "Net,Reference,Pin\nTBD,U1,1\nGND,?,2\n3V3,U2,N/A\nSIG,U3,1\nSIG,U4,1\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
        &[],
        &[netlist],
        &[],
        &[],
        &[],
        &[],
    ));

    assert!(
        messages
            .iter()
            .any(|message| message.contains("row 2 has no net name"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("row 3 has no reference"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("row 4 has no pin/pad"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("multiple nets")),
        "placeholder netlist cells should not create pin conflict noise: {messages:?}"
    );
}

/// A header without records yields an empty-table warning for each supplied role.
#[test]
fn sidecar_tables_with_only_headers_are_reported_as_empty() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\n",
    );
    let centroid = artifact("centroid.csv", "Ref,X,Y,Rotation,Side\n");
    let netlist = artifact("netlist.csv", "Net,Ref,Pin\n");

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[netlist],
        &[],
        &[],
        &[],
        &[],
    ));

    for expected in [
        "BOM file has no component rows",
        "centroid file has no placement rows",
        "netlist file has no pin rows",
    ] {
        assert!(
            messages.iter().any(|message| message.contains(expected)),
            "missing empty-sidecar warning containing {expected:?}"
        );
    }
}

/// Check both reference directions while allowing a shared valid netlist designator.
#[test]
fn netlist_bom_and_centroid_parity_are_checked() {
    let bom = artifact("bom.csv", "Ref,Qty,MPN\nU1,1,MCU\nR1,1,RES\n");
    let centroid = artifact(
        "centroid.csv",
        "Ref,X,Y,Rotation,Side\nU1,1.0,2.0,0,Top\nJ1,3.0,4.0,0,Top\n",
    );
    let netlist = artifact("netlist.csv", "Net,Ref,Pin\nGND,U1,1\nVBUS,J1,1\n");

    let violations =
        production_artifact_readiness(&[bom], &[centroid], &[netlist], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("J1 has no matching BOM"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("U1 has no matching netlist"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("R1 has no matching netlist"))
    );
}
