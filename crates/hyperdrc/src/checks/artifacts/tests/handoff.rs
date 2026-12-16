//! Release notes, package paths and drawing metadata.

use super::*;

/// Distinguish unexpected extensions from stems that omit the expected role.
#[test]
fn text_artifact_paths_report_unknown_extensions_and_role_ambiguous_names() {
    let bom = artifact("parts.data", "Ref,Qty,MPN\nR1,1,RC0603\n");
    let centroid = artifact("widget.csv", "Ref,X,Y,Rotation,Side\nR1,0,0,0,Top\n");
    let netlist = artifact("connectivity.bin", "Net,Ref,Pin\nGND,R1,1\n");
    let readme = artifact(
        "handoff.json",
        "Revision A. Fabrication stackup. Thickness 1.6mm, copper weight 1 oz, ENIG finish, \
         soldermask green, no impedance, panelization none, tented vias, no edge plating, \
         no castellation. DRC/ERC passed, zones refilled, outputs generated, Gerber viewer \
         checked, HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed. \
         Test fixture/programming handoff complete.\n",
    );

    let violations =
        production_artifact_readiness(&[bom], &[centroid], &[netlist], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("BOM artifact extension"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("BOM artifact filename"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("centroid artifact filename"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("netlist artifact extension"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("README artifact extension"))
    );
}

/// Admit common file labels for each text sidecar type.
#[test]
fn text_artifact_paths_allow_common_role_names_and_extensions() {
    let bom = artifact(
        "widget_bom.tsv",
        "Ref\tQty\tMPN\tValue\tFootprint\tManufacturer\tSupplier SKU\nR1\t1\tRC0603\t10k\t0603\tYageo\tSKU-R\n",
    );
    let centroid = artifact(
        "widget_pick_place.pos",
        "Ref X Y Rotation Side\nR1 0 0 0 Top\n",
    );
    let netlist = artifact("widget_netlist.net", "Net,Ref,Pin\nGND,R1,1\n");
    let readme = artifact(
        "release_notes.md",
        "Revision A. Fabrication stackup. Thickness 1.6mm, copper weight 1 oz, ENIG finish, \
         soldermask green, no impedance, panelization none, tented vias, no edge plating, \
         no castellation. DRC/ERC passed, zones refilled, outputs generated, Gerber viewer \
         checked, HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed. \
         Test fixture/programming handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[bom],
        &[centroid],
        &[netlist],
        &[readme],
        &[],
        &[],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("artifact extension"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("artifact filename"))
    );
}

/// A sparse note leaves revision, order, preflight and assembly topics open.
#[test]
fn readme_readiness_requires_revision_and_manufacturing_notes() {
    let readme = artifact("README.md", "Release package for board.\n");

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(messages.iter().any(|message| message.contains("revision")));
    assert!(messages.iter().any(|message| message.contains("stackup")));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("board thickness order intent"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("copper weight order intent"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("via treatment order intent"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("EDA DRC/ERC preflight evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("HyperDRC review preflight evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("pin-1 or polarity review assembly evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("test or programming handoff assembly evidence"))
    );
}

/// A complete release note alone satisfies the applicable text checks.
#[test]
fn readme_readiness_allows_revision_and_fabrication_notes() {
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
         Assembly: pin-1 and polarity reviewed. Test fixture and programming handoff complete.\n\
         First article approval required before production. Acceptance criteria: pass/fail functional test and AQL inspection.\n\
         Lot traceability: supplier lot, date code, COC, and traveler records retained.\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    assert!(
        violations.is_empty(),
        "unexpected README warnings: {:?}",
        messages(&violations)
    );
}

/// Report omitted order choices even when stackup information is present.
#[test]
fn readme_readiness_requires_order_parameter_intent() {
    let readme = artifact(
        "release_notes.md",
        "Revision C. Fabrication notes: 4 layer stackup, 1.2mm thickness, ENIG finish.\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("copper weight order intent"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("soldermask color/process order intent"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("controlled impedance order intent"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("edge plating/castellation order intent"))
    );
}

/// A controlled impedance request needs coupon, stackup or geometry context.
#[test]
fn readme_readiness_expands_impedance_context_warning() {
    let readme = artifact(
        "README.md",
        "Revision C. Fabrication package. Thickness 1.6mm, copper weight 1 oz, ENIG finish, \
         soldermask green, controlled impedance required, panelized tab route, tented vias, \
         no edge plating, no castellation. DRC/ERC passed, zones refilled, outputs generated, \
         Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity \
         reviewed. Test fixture/programming handoff complete.\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("mentions impedance"))
    );
}

/// Report opposite fabrication instructions in the same release note.
#[test]
fn readme_readiness_reports_contradictory_order_intent() {
    let readme = artifact(
        "README.md",
        "Revision E. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green. No impedance, but controlled impedance required. \
         No panel, but panelized tab route requested. No edge plating, but edge plating required. \
         No castellation, but castellated edge required. Tented vias. DRC/ERC passed, zones \
         refilled, outputs generated, Gerber viewer checked, HyperDRC reviewed, no waivers, \
         archive created. Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    for label in [
        "controlled impedance",
        "panelization",
        "edge plating",
        "castellation",
    ] {
        assert!(
            messages
                .iter()
                .any(|message| message.contains("contradictory") && message.contains(label)),
            "missing contradiction for {label}"
        );
    }
}

/// Detect conflicting coating, programming and test fixture directions separately.
#[test]
fn readme_readiness_reports_contradictory_assembly_and_test_intent() {
    let readme = artifact(
        "README.md",
        "Revision AA. Fabrication package. Stackup 2 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green. No impedance. No panelization. Tented vias. No edge plating, \
         no castellation. No conformal coating, but conformal coating required. No programming, but \
         firmware required and flash firmware at test. No test fixture, but ICT required. DRC/ERC passed, \
         zones refilled, outputs generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive \
         created. Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
        &[],
        &[],
        &[readme],
        &[],
        &[],
        &[],
    ));

    for label in ["conformal coating", "programming", "test fixture"] {
        assert!(
            messages
                .iter()
                .any(|message| message.contains("contradictory") && message.contains(label)),
            "missing contradiction for {label}: {messages:?}"
        );
    }
}

/// Preserve all six groups of conflicting parameter choices.
#[test]
fn readme_readiness_reports_conflicting_order_parameters() {
    let readme = artifact(
        "README.md",
        "Revision F. Fabrication package. Stackup 2 layer and 4 layer, 0.8mm and 1.6mm board thickness, \
         1 oz and 2 oz copper weight. Finish: ENIG and HASL. Green mask and black mask. \
         No impedance. Panelization none. Tented vias and filled vias. No edge plating, \
         no castellation. DRC/ERC passed, zones refilled, outputs generated, Gerber viewer \
         checked, HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed. \
         Test fixture/programming handoff complete.\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    for label in [
        "surface finish",
        "soldermask color",
        "via treatment",
        "board thickness",
        "layer count",
        "copper weight",
    ] {
        assert!(
            messages
                .iter()
                .any(|message| message.contains("contradictory") && message.contains(label)),
            "missing contradiction for {label}"
        );
    }
}

/// Digital notes cannot stand in for time above liquidus on a dense package.
#[test]
fn reflow_handoff_requires_separate_tal() {
    for (note, missing) in [
        ("Digital controller", true),
        ("Digital controller (TAL: 45s)", false),
    ] {
        let bom = artifact("bom.csv", "Ref,Qty,MPN,Footprint\nU1,1,MCU,QFN32\n");
        let readme = artifact("README.md", note);
        let findings = production_artifact_readiness(&[bom], &[], &[], &[readme], &[], &[], &[]);
        assert_eq!(
            messages(&findings)
                .iter()
                .any(|m| m.contains("README does not mention reflow profile")),
            missing,
            "{note}"
        );
    }
}

/// A diagram supplies no silver finish and aerospace supplies no coating specification.
#[test]
fn finish_handoff_requires_separate_iag_and_osp() {
    for (note, wire, press, absent) in [
        ("Wire bond diagram", true, false, true),
        ("Wire bond diagram, finish: IAg", false, false, false),
        ("Aerospace press-fit", false, false, true),
        ("Aerospace press-fit (OSP)", false, true, false),
        ("Aerospace press-fit (ENIG)", false, false, false),
    ] {
        let readme = artifact("README.md", note);
        let findings = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
        let warnings = messages(&findings);
        for (phrase, expected) in [
            ("README mentions wire bonding", wire),
            ("README mentions press-fit hardware", press),
            ("does not mention surface finish order intent", absent),
            ("contradictory surface finish", false),
        ] {
            assert_eq!(
                warnings.iter().any(|m| m.contains(phrase)),
                expected,
                "{note}: {phrase}"
            );
        }
    }
}

/// Request compatibility review for four assembly classes on a HASL board.
#[test]
fn readme_readiness_flags_surface_finish_compatibility_risks() {
    let readme = artifact(
        "README.md",
        "Revision SF. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         HASL finish, soldermask green. No impedance. Panelization none. Tented vias. \
         No edge plating, no castellation. Assembly includes BGA and QFN packages plus card edge \
         gold fingers, press-fit pins, and wire bond pads. DRC/ERC passed, zones refilled, outputs \
         generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. Pin-1 and \
         polarity reviewed. Test fixture/programming handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
        &[],
        &[],
        &[readme],
        &[],
        &[],
        &[],
    ));

    for expected in [
        "edge contacts",
        "fine-pitch, BGA",
        "press-fit hardware",
        "wire bonding",
    ] {
        assert!(
            messages.iter().any(|message| message.contains(expected)),
            "missing surface-finish warning containing {expected}: {messages:?}"
        );
    }
}

/// Recognize explicit plating and bonding finish evidence.
#[test]
fn readme_readiness_accepts_explicit_surface_finish_handoffs() {
    let readme = artifact(
        "README.md",
        "Revision SG. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENEPIG finish with hard gold contact fingers, soldermask green. No impedance. Panelization none. \
         Tented vias. No edge plating, no castellation. Assembly includes BGA and QFN packages, press-fit pins, \
         and wire bond pads. DRC/ERC passed, zones refilled, outputs generated, Gerber viewer checked, \
         HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed. \
         Test fixture/programming handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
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
            .any(|message| message.contains("finish compatibility")
                || message.contains("finish with"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("edge contacts")
                || message.contains("fine-pitch")
                || message.contains("press-fit hardware")
                || message.contains("wire bonding"))
    );
}

/// Check a panel drawing against single-board intent and double-sided claims against placements.
#[test]
fn readme_readiness_checks_panel_and_double_sided_handoff_parity() {
    let readme = artifact(
        "README.md",
        "Revision H. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance. Panelization: no panel, single board only. \
         Tented vias, no edge plating, no castellation. DRC/ERC passed, zones refilled, outputs \
         generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. \
         Assembly: double-sided assembly, pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );
    let centroid = artifact("centroid.csv", "Ref,X,Y,Rotation,Side\nR1,0,0,0,Top\n");
    let rout = file("widget_panel_route.dxf", 256);

    let violations =
        production_artifact_readiness(&[], &[centroid], &[], &[readme], &[], &[], &[rout]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("not panelized")
                && message.contains("rout/panel drawing"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("double-sided")
                && message.contains("no bottom-side placements"))
    );
}

/// Panelized routing instructions need a rout drawing.
#[test]
fn readme_readiness_requires_rout_artifact_when_panelization_is_requested() {
    let readme = artifact(
        "README.md",
        "Revision I. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance. Panelized tab route with mouse-bite rails. \
         Tented vias, no edge plating, no castellation. DRC/ERC passed, zones refilled, outputs \
         generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. \
         Assembly: pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("requests panelization")
                && message.contains("no rout/panel drawing"))
    );
}

/// Unexpectedly sparse through-hole and coating instructions prompt separate warnings.
#[test]
fn readme_readiness_requires_conditional_assembly_process_notes() {
    let readme = artifact(
        "README.md",
        "Revision J. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance. Panelization none. Tented vias, no edge plating, \
         no castellation. Assembly includes through-hole pin headers and conformal coating. DRC/ERC passed, \
         zones refilled, outputs generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive \
         created. Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("selective/wave solder process notes"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("coating keepout") && message.contains("cleanliness"))
    );
}

/// Accept solder pallet and coating fixture language for the corresponding processes.
#[test]
fn readme_readiness_allows_conditional_assembly_process_notes() {
    let readme = artifact(
        "README.md",
        "Revision K. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance. Panelization none. Tented vias, no edge plating, \
         no castellation. Assembly includes through-hole pin headers; selective solder process uses solder \
         pallet clearance and solder thieves. Conformal coating required with coating keepout, coating fixture, \
         and cleanliness/no-clean flux review. DRC/ERC passed, zones refilled, outputs generated, Gerber viewer \
         checked, HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed. Test fixture \
         handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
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
            .any(|message| message.contains("selective/wave solder process notes"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("coating keepout") && message.contains("cleanliness"))
    );
}

/// Use BOM classes to request solder, inspection and programming guidance.
#[test]
fn bom_driven_assembly_risks_require_readme_handoff_notes() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\nJ1,1,CONN-TH,Through-hole connector,Pin Header,Vendor,SKU-J,Active,ALT-J\nU1,1,MCU-BGA,MCU with firmware,BGA100,Vendor,SKU-U,Active,ALT-U\n",
    );
    let readme = artifact(
        "README.md",
        "Revision P. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. DRC/ERC passed, zones refilled, outputs generated, Gerber viewer checked, \
         HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed.\n",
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
        messages
            .iter()
            .any(|message| message.contains("through-hole")
                && message.contains("J1")
                && message.contains("README"))
    );
    assert!(messages.iter().any(|message| {
        message.contains("inspection-sensitive")
            && message.contains("U1")
            && message.contains("X-ray")
    }));
    assert!(messages.iter().any(|message| {
        message.contains("programmable") && message.contains("U1") && message.contains("firmware")
    }));
}

/// Recognize the matching README handoffs for a connector and controller.
#[test]
fn bom_driven_assembly_risks_accept_explicit_readme_handoff_notes() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\nJ1,1,CONN-TH,Through-hole connector,Pin Header,Vendor,SKU-J,Active,ALT-J\nU1,1,MCU-BGA,MCU with firmware,BGA100,Vendor,SKU-U,Active,ALT-U\n",
    );
    let readme = artifact(
        "README.md",
        "Revision Q. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. Assembly includes selective solder process notes for pin headers. \
         BGA X-ray and AOI inspection handoff complete. Firmware programming via SWD test fixture uses \
         firmware revision 1.2.3 with SHA256 checksum and functional test acceptance records. \
         DRC/ERC passed, zones refilled, outputs generated, Gerber viewer checked, \
         HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity reviewed.\n",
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
        !messages.iter().any(
            |message| message.contains("bom-readme-assembly-process-parity")
                || message.contains("BOM includes likely through-hole")
                || message.contains("inspection-sensitive")
                || message.contains("BOM includes likely programmable")
        ),
        "explicit process notes should suppress BOM-driven handoff warnings: {messages:?}"
    );
}

/// A generic programming statement leaves version, method and acceptance unspecified.
#[test]
fn bom_driven_programming_requires_traceability_method_and_acceptance_notes() {
    let bom = artifact(
        "bom.csv",
        "Reference,Quantity,MPN,Value,Footprint,Manufacturer,Supplier,Lifecycle,Approved Alternate\nU1,1,STM32F4,MCU firmware,QFP64,Vendor,SKU-U,Active,ALT-U\n",
    );
    let readme = artifact(
        "README.md",
        "Revision PRG. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. Firmware programming handoff complete. DRC/ERC passed, zones refilled, \
         outputs generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. \
         Pin-1 and polarity reviewed.\n",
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
        messages
            .iter()
            .any(|message| message.contains("firmware revision"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("SWD/JTAG/bootloader"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("functional-test acceptance"))
    );
}

/// Check marking area, identifier and shipping guidance independently.
#[test]
fn readme_readiness_checks_marking_serialization_and_packaging_handoffs() {
    let readme = artifact(
        "README.md",
        "Revision SER. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. Add date code, barcode serialization, and production packaging. DRC/ERC passed, \
         zones refilled, outputs generated, Gerber viewer checked, HyperDRC reviewed, no waivers, \
         archive created. Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
        &[],
        &[],
        &[readme],
        &[],
        &[],
        &[],
    ));

    assert!(
        messages
            .iter()
            .any(|message| message.contains("allowed marking zones"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("allowed marking zone"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("serial format"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("ESD") && message.contains("packaging"))
    );
}

/// A fabrication drawing alone cannot establish the allowed marking zone.
#[test]
fn readme_readiness_requires_marking_zone_handoff_even_with_fab_drawing() {
    let readme = artifact(
        "README.md",
        "Revision SERZ. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. Add UL mark, date code, and revision text. DRC/ERC passed, zones refilled, \
         outputs generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. \
         Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );
    let fab = file("widget_fab.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[],
        &[],
        &[],
        &[readme],
        &[fab],
        &[],
        &[],
    ));

    assert!(messages.iter().any(|message| {
        message.contains("fabrication markings") && message.contains("allowed marking zone")
    }));
    assert!(
        !messages.iter().any(|message| {
            message.contains("no fabrication drawing artifact")
                && message.contains("allowed marking zones")
        }),
        "fab drawing should satisfy drawing parity, got {messages:?}"
    );
}

/// Recognize label location, serial records and protective packing instructions.
#[test]
fn readme_readiness_accepts_marking_serialization_and_packaging_handoffs() {
    let readme = artifact(
        "README.md",
        "Revision SER2. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, no panelization, tented vias, no edge plating, \
         no castellation. Date code and barcode serialization use serial format WID-####, serial range \
         WID-0001..WID-0100, label location in fab drawing, and lot record traceability handoff. \
         Packaging uses ESD bag, moisture barrier, desiccant, and lot label. DRC/ERC passed, zones refilled, \
         outputs generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. \
         Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );
    let fab = file("widget_fab.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[],
        &[],
        &[],
        &[readme],
        &[fab],
        &[],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("allowed marking zones")
                || message.contains("serial format")
                || message.contains("packaging or shipping"))
    );
}

/// Check required drawing roles for controlled impedance, plated edges and special assembly.
#[test]
fn readme_readiness_requires_drawings_for_special_fabrication_and_assembly_handoffs() {
    let centroid = artifact("centroid.csv", "Ref,X,Y,Rotation,Side\nU1,0,0,0,Bottom\n");
    let readme = artifact(
        "README.md",
        "Revision L. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green. Controlled impedance required with coupon. Panelization none. \
         Tented vias, edge plating required, castellated edge required. Assembly: double-sided assembly \
         with through-hole pin header; selective solder process uses solder pallet clearance. Conformal \
         coating required with coating keepout and cleanliness review. DRC/ERC passed, zones refilled, \
         outputs generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. \
         Pin-1 and polarity reviewed. Test fixture handoff complete.\n",
    );

    let violations = production_artifact_readiness(&[], &[centroid], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("controlled impedance")
                && message.contains("no fabrication drawing"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("edge plating or castellations")
                && message.contains("no fabrication drawing"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("double-sided")
                && message.contains("no assembly drawing"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("special assembly process")
                && message.contains("no assembly drawing"))
    );
}

/// Accept supplied fabrication and assembly drawings for the stated processes.
#[test]
fn readme_readiness_accepts_drawings_for_special_fabrication_and_assembly_handoffs() {
    let centroid = artifact("centroid.csv", "Ref,X,Y,Rotation,Side\nU1,0,0,0,Bottom\n");
    let readme = artifact(
        "README.md",
        "Revision M. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green. Controlled impedance required with coupon. Panelization none. \
         Tented vias, edge plating required. Assembly: double-sided assembly with through-hole pin header; \
         selective solder process uses solder pallet clearance. DRC/ERC passed, zones refilled, outputs \
         generated, Gerber viewer checked, HyperDRC reviewed, no waivers, archive created. Pin-1 and polarity \
         reviewed. Test fixture handoff complete.\n",
    );
    let fab = file("widget_fab.pdf", 256);
    let assembly = file("widget_assembly.pdf", 256);

    let messages = messages(&production_artifact_readiness(
        &[],
        &[centroid],
        &[],
        &[readme],
        &[fab],
        &[assembly],
        &[],
    ));

    assert!(
        !messages
            .iter()
            .any(|message| message.contains("no fabrication drawing"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("no assembly drawing"))
    );
}

/// Check regeneration, overlays, waiver review and archive evidence separately.
#[test]
fn readme_readiness_requires_preflight_evidence() {
    let readme = artifact(
        "README.md",
        "Revision D. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, panelization none, tented vias, \
         no edge plating, no castellation.\n",
    );

    let violations = production_artifact_readiness(&[], &[], &[], &[readme], &[], &[], &[]);
    let messages = messages(&violations);

    assert!(
        messages
            .iter()
            .any(|message| message.contains("zone refill preflight evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("independent viewer review preflight evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("waiver review preflight evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("review overlay artifacts preflight evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("waiver or baseline diff preflight evidence"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("submitted package archive preflight evidence"))
    );
}

/// A packet claim activates concrete document and unresolved-question checks.
#[test]
fn readme_readiness_requires_review_packet_evidence_when_claimed() {
    let readme = artifact(
        "README.md",
        "Revision ERP. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, panelization none, tented vias, no edge plating, \
         no castellation. Preflight: DRC/ERC passed, zones refilled, outputs generated, Gerber viewer \
         checked, HyperDRC reviewed, no waivers, SVG overlay artifact generated, waiver diff and baseline diff reviewed, archive created. Assembly: pin-1 and polarity reviewed. \
         Test fixture handoff complete. First article approval required before production. Acceptance \
         criteria: pass/fail functional test and AQL inspection. Lot traceability retained. Engineering \
         review packet ready.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
        &[],
        &[],
        &[readme],
        &[],
        &[],
        &[],
    ));

    for expected in [
        "checklist summary",
        "rule deck",
        "plots",
        "DRC/ERC reports",
        "BOM/centroid checks",
        "open manufacturing questions",
    ] {
        assert!(
            messages
                .iter()
                .any(|message| message.contains("review packet") && message.contains(expected)),
            "missing review-packet warning containing {expected}: {messages:?}"
        );
    }
}

/// A documented checklist, rule deck, plots, reports and open questions satisfy the packet.
#[test]
fn readme_readiness_accepts_complete_review_packet_evidence() {
    let readme = artifact(
        "README.md",
        "Revision ERP2. Fabrication package. Stackup 4 layer, thickness 1.6mm, copper weight 1 oz, \
         ENIG finish, soldermask green, no impedance, panelization none, tented vias, no edge plating, \
         no castellation. Preflight: DRC/ERC passed, zones refilled, outputs generated, Gerber viewer \
         checked, HyperDRC reviewed, no waivers, SVG overlay artifact generated, waiver diff and baseline diff reviewed, archive created. Assembly: pin-1 and polarity reviewed. \
         Test fixture handoff complete. First article approval required before production. Acceptance \
         criteria: pass/fail functional test and AQL inspection. Lot traceability retained. Engineering \
         review packet: checklist summary, stackup, HyperDRC rule deck, Gerber plots, DRC/ERC reports, \
         BOM/centroid checks, and no open manufacturing questions.\n",
    );

    let messages = messages(&production_artifact_readiness(
        &[],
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
            .any(|message| message.contains("review packet")),
        "complete review packet evidence should not warn: {messages:?}"
    );
}

/// Check empty drawings, short placeholders, unknown extensions and role naming.
#[test]
fn drawing_artifact_readiness_reports_empty_unknown_or_role_ambiguous_files() {
    let fab = file("board_notes.txt", 0);
    let assembly = file("generic.pdf", 128);
    let rout = file("panel_route.dxf", 12);

    let violations =
        production_artifact_readiness(&[], &[], &[], &[], &[fab], &[assembly], &[rout]);
    let messages = messages(&violations);

    assert!(messages.iter().any(|message| message.contains("empty")));
    assert!(messages.iter().any(|message| message.contains("extension")));
    assert!(
        messages
            .iter()
            .any(|message| message.contains("assembly drawing artifact filename"))
    );
    assert!(
        !messages
            .iter()
            .any(|message| message.contains("rout drawing artifact filename"))
    );
    assert!(
        messages
            .iter()
            .any(|message| message.contains("only 12 bytes"))
    );
}

/// Admit named plot, image and routing files above the placeholder threshold.
#[test]
fn drawing_artifact_readiness_allows_common_named_formats() {
    assert!(
        production_artifact_readiness(
            &[],
            &[],
            &[],
            &[],
            &[
                file("widget_fab.pdf", 128),
                file("widget_fabrication_plot.ps", 128),
            ],
            &[
                file("widget_assembly.svg", 128),
                file("widget_assembly_plot.eps", 128),
            ],
            &[
                file("widget_vscore.dxf", 128),
                file("widget_panel_route.hpgl", 128),
            ],
        )
        .is_empty()
    );
}
