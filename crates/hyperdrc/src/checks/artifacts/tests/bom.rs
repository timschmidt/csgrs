//! Part metadata, assembly risks and required handoffs.

use super::*;

/// A complete two-face release has no warning when all records and drawing roles agree.
#[test]
fn complete_bom_and_centroid_with_matching_refs_is_clean() {
    let bom = artifact(
        "bom.csv",
        "Ref,Qty,MPN,Value,Footprint,Manufacturer,Supplier SKU,Lifecycle,Approved Alternate,Side\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,RC0603_ALT,Top\nC1,1,CC0603,100nF,0603,Murata,SKU-C,Active,CC0603_ALT,Bottom\n",
    );
    let centroid = artifact(
        "centroid.csv",
        "# units mm; origin aux origin; rotation convention clockwise degrees\nDesignator,X,Y,Rotation,Side\nR1,1.0,2.0,90,Top\nC1,3.0,4.0,0,Bottom\n",
    );
    let readme = artifact(
        "README.md",
        "Revision B production package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no controlled-impedance coupon.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. SVG overlay artifact generated; waiver diff and baseline diff reviewed. Submitted package archived.\n\
         Assembly: double-sided assembly, pin-1 and polarity reviewed. Test fixture and programming handoff complete.\n\
         First article approval required before production. Acceptance criteria: pass/fail functional test and AQL inspection.\n\
         Lot traceability: supplier lot, date code, COC, and traveler records retained.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let violations =
        production_artifact_readiness(&[bom], &[centroid], &[], &[readme], &[], &[assembly], &[]);
    assert!(
        violations.is_empty(),
        "unexpected clean-package artifact warnings: {:?}",
        messages(&violations)
    );
}

/// Missing procurement headings and repeated designators must each survive review.
#[test]
fn bom_readiness_reports_missing_columns_duplicate_refs_and_blank_parts() {
    let bom = artifact("bom.csv", "Reference,Quantity\nR1,1\nR1,2\nC1,1\n");

    let violations = production_artifact_readiness(&[bom], &[], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(messages.iter().any(|message| message.contains("no part")));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("value or description"))
    );
    assert!(messages.iter().any(|message| message.contains("footprint")));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("manufacturer column"))
    );
    assert!(messages.iter().any(|message| message.contains("supplier")));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("R1 appears"))
    );
}

/// Blank value and footprint cells warn on fitted rows only.
#[test]
fn bom_readiness_reports_empty_value_and_package_cells() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier\nR1,1,RC0603,,0603,Yageo,DistA\nC1,1,CC0603,100nF,,Murata,DistB\nD1,0,DNP,,,,\n",
    );

    let violations = production_artifact_readiness(&[bom], &[], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("no populated value"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no populated footprint"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("BOM row 4 has no populated"))
    );
}

/// Track part reuse independently across value, footprint, maker, supplier and lifecycle.
#[test]
fn bom_readiness_reports_missing_procurement_cells_and_conflicting_part_metadata() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier SKU,Lifecycle,Approved Alternate\nR1,1,RC0603,10k,0603,Yageo,SKU1,Active,ALT1\nR2,1,RC0603,1k,0402,,,NRND,\nR3,1,RC0603,10k,0603,Vishay,SKU2,Active,ALT2\nC1,1,CC0603,100nF,0603,Murata,SKU2,Active,ALT3\n",
    );

    let violations = production_artifact_readiness(&[bom], &[], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("no populated manufacturer"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no populated supplier"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("requires procurement review"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no approved alternate"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple values") && message.contains("RC0603"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple footprints") && message.contains("RC0603"))
    );
    assert!(messages.iter().any(
        |message| message.contains("multiple manufacturers") && message.contains("RC0603")
    ));
    assert!(messages.iter().any(
        |message| message.contains("multiple supplier/distributor/SKU")
            && message.contains("RC0603")
    ));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("multiple lifecycle/status")
                && message.contains("RC0603"))
    );
    assert!(messages.iter().any(|message| message.contains("SKU2")
        && message.contains("multiple parts")
        && message.contains("CC0603")
        && message.contains("RC0603")));
}

/// Reject an alternate identical to the row's primary part.
#[test]
fn bom_readiness_reports_primary_part_reused_as_approved_alternate() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,RC0603\nC1,1,CC0603,100nF,0603,Murata,SKU-C,Active,CC0603-ALT\n",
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
            .any(|message| message.contains("approved alternate/substitute")
                && message.contains("same as the primary part"))
    );
}

/// Both a restricted design status and an engineering sample require review.
#[test]
fn bom_readiness_flags_broader_lifecycle_risks() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\nU1,1,MCU123,MCU,QFN32,Vendor,SKU-U,not for new design,ALT-U\nU2,1,ASIC123,ASIC,BGA100,Vendor,SKU-A,engineering sample,ALT-A\n",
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

    assert_eq!(
        messages
            .iter()
            .filter(|message| message.contains("requires procurement review"))
            .count(),
        2
    );
}

/// Flag absent polarity, moisture and height columns on the corresponding part families.
#[test]
fn bom_readiness_reports_missing_polarity_msl_and_height_handoff_metadata() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\nD1,1,LED0603,LED,0603 LED,LiteOn,DistA,Active,ALT1\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2\nJ1,1,USB-C,USB connector,USB-C,Vendor,DistC,Active,ALT3\n",
    );

    let violations = production_artifact_readiness(&[bom], &[], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("polarity/orientation column"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("moisture/MSL column"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("component-height column"))
    );
}

/// Admit explicit marking, moisture and positive-height cells without local warnings.
#[test]
fn bom_readiness_allows_explicit_polarity_msl_and_height_handoff_metadata() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nD1,1,LED0603,LED,0603 LED,LiteOn,DistA,Active,ALT1,Cathode mark reviewed,1,0.8mm\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9\nJ1,1,USB-C,USB connector,USB-C,Vendor,DistC,Active,ALT3,Pin 1 on shell,1,3.2mm\n",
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
        !messages
            .iter()
            .any(|message| message.contains("polarity/orientation"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("moisture/MSL"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("component-height"))
    );
}

/// Row-level orientation notes cannot supply a missing README or drawing.
#[test]
fn bom_readiness_requires_package_level_polarity_handoffs() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nD1,1,LED0603,LED,0603 LED,LiteOn,DistA,Active,ALT1,Cathode mark reviewed,1,0.8mm\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9mm\n",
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
            .any(|message| message.contains("README does not mention polarity"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no assembly drawing artifact")
                && message.contains("visible polarity/pin-1 marks"))
    );
}

/// Accept a drawing and an explicit orientation review for the polarized group.
#[test]
fn bom_readiness_accepts_package_level_polarity_handoffs() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nD1,1,LED0603,LED,0603 LED,LiteOn,DistA,Active,ALT1,Cathode mark reviewed,1,0.8mm\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision C package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed against assembly drawing. X-ray inspection for QFN voiding.\n\
         Packaging: MSL dry pack with desiccant and humidity card. ESD bag and lot label required.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(
        !messages.iter().any(
            |message| message.contains("README does not mention polarity")
                || message.contains("visible polarity/pin-1 marks")
        ),
        "package-level polarity handoffs should be satisfied, got {messages:?}"
    );
}

/// Identify the particular QFN missing package-level moisture instructions.
#[test]
fn bom_readiness_requires_package_level_moisture_handoff() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision C package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed against assembly drawing.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(
        messages.iter().any(
            |message| message.contains("README does not mention MSL") && message.contains("U1")
        )
    );
}

/// Recognize dry packing and humidity controls as moisture evidence.
#[test]
fn bom_readiness_accepts_package_level_moisture_handoff() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision C package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed against assembly drawing.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n\
         Reflow profile: SAC305 oven recipe with soak, peak temperature, and ramp-rate limits.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("README does not mention MSL")),
        "MSL handoff should be satisfied, got {messages:?}"
    );
}

/// A QFN and LGA module both need reflow documentation.
#[test]
fn bom_readiness_requires_reflow_profile_handoff_for_dense_packages() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9mm\nU2,1,RF123,RF module,LGA module,Vendor,DistC,Active,ALT3,Pin 1 dot,3,1.2mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision E package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed against assembly drawing. X-ray inspection for LGA module.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(messages.iter().any(|message| {
        message.contains("README does not mention reflow profile")
            && message.contains("U1")
            && message.contains("U2")
    }));
}

/// A validated oven profile supplies the requested thermal process cues.
#[test]
fn bom_readiness_accepts_reflow_profile_handoff_for_dense_packages() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision E package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed against assembly drawing. X-ray inspection for QFN.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n\
         Reflow profile: validated oven recipe with soak, peak temperature, ramp rate, and time above liquidus.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("README does not mention reflow profile")),
        "reflow handoff should be satisfied, got {messages:?}"
    );
}

/// List both low-clearance packages lacking residue controls.
#[test]
fn bom_readiness_requires_low_standoff_cleanliness_handoff() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9mm\nU2,1,SENSOR123,Sensor,WLCSP,Vendor,DistC,Active,ALT3,Pin 1 dot,3,0.6mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision L package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed against assembly drawing. X-ray inspection for WLCSP.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n\
         Reflow profile: validated oven recipe with soak, peak temperature, ramp rate, and time above liquidus.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(messages.iter().any(
        |message| message.contains("low-standoff package references")
            && message.contains("U1")
            && message.contains("U2")
            && message.contains("cleanliness")
    ));
}

/// Recognize cleaning and contamination instructions for a QFN.
#[test]
fn bom_readiness_accepts_low_standoff_cleanliness_handoff() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,MCU123,MCU,QFN32,Vendor,DistB,Active,ALT2,Pin 1 dot,3,0.9mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision L package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed against assembly drawing. X-ray inspection for QFN.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n\
         Reflow profile: validated oven recipe with soak, peak temperature, ramp rate, and time above liquidus.\n\
         Cleanliness: no-clean flux residue and ionic contamination controls reviewed for low-standoff packages.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("low-standoff package references")),
        "cleanliness handoff should be satisfied, got {messages:?}"
    );
}

/// Request insertion notes and both drawing roles for a compliant connector.
#[test]
fn bom_readiness_requires_press_fit_process_and_drawing_handoffs() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nJ1,1,PF-100,Press-fit compliant pin connector,2x20 press-fit,Vendor,DistA,Active,ALT1,Pin 1 mark,1,12mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision PF package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed. Component height and enclosure clearance reviewed.\n",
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

    assert!(messages.iter().any(
        |message| message.contains("press-fit/compliant-pin references")
            && message.contains("README does not mention press-fit process")
    ));
    assert!(messages.iter().any(|message| {
        message.contains("press-fit/compliant-pin references")
            && message.contains("no fabrication drawing artifact")
    }));
    assert!(messages.iter().any(|message| {
        message.contains("press-fit/compliant-pin references")
            && message.contains("no assembly drawing artifact")
    }));
}

/// Accept explicit force, hole, tooling and drawing evidence for press fit.
#[test]
fn bom_readiness_accepts_press_fit_process_and_drawing_handoffs() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nJ1,1,PF-100,Press-fit compliant pin connector,2x20 press-fit,Vendor,DistA,Active,ALT1,Pin 1 mark,1,12mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision PF package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed. Component height and enclosure clearance reviewed.\n\
         Press-fit process: compliant-pin insertion force, finished-hole tolerance, press tooling, and support fixture reviewed.\n",
    );
    let fab = file("widget_fab.pdf", 256);
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[fab],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("press-fit/compliant-pin references")),
        "press-fit handoff should be satisfied, got {messages:?}"
    );
}

/// Request bonding notes and separate fabrication and assembly drawings for a bare die.
#[test]
fn bom_readiness_requires_wire_bond_process_and_drawing_handoffs() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,COB-DIE-1,Bare die wire bond sensor,chip-on-board bond pad array,Vendor,DistA,Active,ALT1,Die corner 1,3,0.4mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision WB package.\n\
         Stackup: 4 layer, 1.0mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n\
         Cleanliness: no-clean flux residue and ionic contamination controls reviewed for low-standoff packages.\n",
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
        message.contains("wire-bond or chip-on-board references")
            && message.contains("README does not mention wire bonding")
    }));
    assert!(messages.iter().any(|message| {
        message.contains("wire-bond or chip-on-board references")
            && message.contains("no fabrication drawing artifact")
    }));
    assert!(messages.iter().any(|message| {
        message.contains("wire-bond or chip-on-board references")
            && message.contains("no assembly drawing artifact")
    }));
}

/// Accept die attach, bond map and process language together with both drawings.
#[test]
fn bom_readiness_accepts_wire_bond_process_and_drawing_handoffs() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,COB-DIE-1,Bare die wire bond sensor,chip-on-board bond pad array,Vendor,DistA,Active,ALT1,Die corner 1,3,0.4mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision WB package.\n\
         Stackup: 4 layer, 1.0mm board thickness, 1 oz copper weight.\n\
         Finish: ENEPIG soft gold for wire bond pads. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Wire bonding: die attach, bond map, loop height, and bond pull test handoff reviewed.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n\
         Cleanliness: no-clean flux residue and ionic contamination controls reviewed for low-standoff packages.\n",
    );
    let fab = file("widget_fab.pdf", 256);
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[fab],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("wire-bond or chip-on-board references")),
        "wire-bond handoff should be satisfied, got {messages:?}"
    );
}

/// Report both tall components when enclosure notes and drawings are absent.
#[test]
fn bom_readiness_requires_package_level_height_handoff_for_tall_parts() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nJ1,1,USB-C,USB connector,USB-C,Vendor,DistC,Active,ALT3,Pin 1 on shell,1,8.5mm\nBT1,1,BAT123,Battery holder,Keystone,Vendor,DistB,Active,ALT2,Polarity mark,1,12.0mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision H package.\n\
         Stackup: 2 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed. Test fixture handoff complete.\n",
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
        message.contains("component heights above")
            && message.contains("README does not mention component height")
            && message.contains("J1")
            && message.contains("BT1")
    }));
    assert!(messages.iter().any(|message| {
        message.contains("component heights above")
            && message.contains("no assembly drawing artifact")
            && message.contains("height/keepout review")
    }));
}

/// Accept enclosure clearance review and the assembly drawing together.
#[test]
fn bom_readiness_accepts_package_level_height_handoff_for_tall_parts() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nJ1,1,USB-C,USB connector,USB-C,Vendor,DistC,Active,ALT3,Pin 1 on shell,1,8.5mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision H package.\n\
         Stackup: 2 layer, 1.6mm board thickness, 1 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed. Component height and enclosure clearance reviewed against mechanical keepout.\n\
         Test fixture handoff complete.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("component heights above")),
        "height handoff should be satisfied, got {messages:?}"
    );
}

/// A regulator and high-power LED both require thermal handoff and drawing review.
#[test]
fn bom_readiness_requires_thermal_validation_handoff_for_hot_parts() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,BUCK-10A,10A buck regulator with exposed pad,QFN32 thermal pad,Vendor,DistA,Active,ALT1,Pin 1 dot,3,0.9mm\nLED1,1,LED-3W,High power LED,3535 high-power LED,Vendor,DistL,Active,ALT2,Anode mark,2,1.8mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision TH package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 2 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed. X-ray inspection for QFN.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n\
         Reflow profile: validated oven recipe with soak, peak temperature, ramp rate, and time above liquidus.\n\
         Cleanliness: no-clean flux residue and ionic contamination controls reviewed for low-standoff packages.\n",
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
        message.contains("heat-dissipating references")
            && message.contains("README does not mention thermal validation")
            && message.contains("U1")
            && message.contains("LED1")
    }));
    assert!(messages.iter().any(|message| {
        message.contains("heat-dissipating references")
            && message.contains("no assembly drawing artifact")
    }));
}

/// Explicit thermal and airflow review plus a drawing resolves both handoff warnings.
#[test]
fn bom_readiness_accepts_thermal_validation_handoff_for_hot_parts() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nU1,1,BUCK-10A,10A buck regulator with exposed pad,QFN32 thermal pad,Vendor,DistA,Active,ALT1,Pin 1 dot,3,0.9mm\nLED1,1,LED-3W,High power LED,3535 high-power LED,Vendor,DistL,Active,ALT2,Anode mark,2,1.8mm\n",
    );
    let readme = artifact(
        "README.md",
        "Revision TH package.\n\
         Stackup: 4 layer, 1.6mm board thickness, 2 oz copper weight.\n\
         Finish: ENIG. Soldermask: green.\n\
         Controlled impedance: no impedance.\n\
         Panelization: no panel, single board only.\n\
         Via treatment: tented vias. Edge plating: no edge plating. Castellations: no castellation.\n\
         Preflight: DRC/ERC passed, zones refilled, outputs generated and reloaded in Gerber viewer.\n\
         HyperDRC reviewed with no waivers. Submitted package archived.\n\
         Assembly: pin-1 and polarity reviewed. X-ray inspection for QFN.\n\
         Thermal validation: temperature rise, derating, airflow, thermal vias, and heat spreader reviewed.\n\
         Packaging: MSL dry pack with desiccant, humidity card, and moisture barrier bag.\n\
         Reflow profile: validated oven recipe with soak, peak temperature, ramp rate, and time above liquidus.\n\
         Cleanliness: no-clean flux residue and ionic contamination controls reviewed for low-standoff packages.\n",
    );
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[],
        &[],
        &[readme],
        &[],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("heat-dissipating references")),
        "thermal validation handoff should be satisfied, got {messages:?}"
    );
}

/// Placeholder strings cannot supply manufacturing or procurement evidence.
#[test]
fn bom_readiness_treats_placeholder_cells_as_missing_release_metadata() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate,Polarity,MSL,Height\nD1,1,TBD,N/A,?,unknown,pending,select,none,TBD,N/A,TBD\nU1,1,MCU123,MCU,QFN32,Vendor,SKU-U,Active,ALT-U,Pin 1 reviewed,N/A,0.9\nJ1,1,USB-C,USB connector,USB-C,Vendor,SKU-J,Active,ALT-J,Pin 1 reviewed,1,TBD\n",
    );

    let violations = production_artifact_readiness(&[bom], &[], &[], &[], &[], &[], &[]);
    let messages = messages(&violations);

    for expected in [
        "no populated part identifier",
        "no populated manufacturer",
        "no populated supplier/distributor/SKU",
        "no populated lifecycle/status",
        "no approved alternate/substitute",
        "no populated value/description",
        "no populated footprint/package",
        "no populated polarity/orientation note",
        "no populated moisture/MSL handling note",
        "no valid populated height",
    ] {
        assert!(
            messages.iter().any(|message| message.contains(expected)),
            "missing warning containing {expected:?}"
        );
    }
}

/// Unreleased alternatives cannot create conflicts with a populated part record.
#[test]
fn placeholder_procurement_cells_do_not_create_conflict_noise() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\nR1,1,RC0603,10k,0603,Yageo,SKU-R,Active,ALT-R\nR2,1,RC0603,TBD,unknown,unknown,pending,pending,TBD\n",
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
        !messages
            .iter()
            .any(|message| message.contains("multiple values")
                || message.contains("multiple footprints")
                || message.contains("multiple manufacturers")
                || message.contains("multiple supplier/distributor/SKU")
                || message.contains("multiple lifecycle/status")),
        "placeholder cells should only produce missing-field warnings, got {messages:?}"
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("no populated value/description"))
    );
}
