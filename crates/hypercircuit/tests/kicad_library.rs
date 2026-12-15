//! Exercise KiCad library import through reusable part validation and consumption by a checked design.
#![cfg(feature = "interchange")]

use std::path::Path;

use hypercircuit::{
    BoardOutline, Design, DeviceModelId, DeviceModelKind, DrillShape, KiCadLibraryImportError,
    KiCadLibraryImportOmission, KiCadPartLibraryImportOptions, KiCadPartLibraryImportReport,
    LandPatternId, PartInstance, PcbStackup, Real, SchematicPoint, SchematicSymbolDefinitionId,
    SymbolUnitPlacement,
};
use hyperlattice::Point2;
use hyperpath::TraceLayer;

/// Symbol inheritance fixture with two passive pins and an unsupported curve.
const SYMBOL_LIBRARY: &str = r#"
(kicad_symbol_lib
  (version 20241209)
  (generator kicad_symbol_editor)
  (symbol "Base"
    (in_bom yes)
    (on_board yes)
    (property "Reference" "R" (at 0 0 0) (effects (font (size 1.27 1.27))))
    (property "Value" "Base" (at 0 0 0) (effects (font (size 1.27 1.27))))
    (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27))))
    (property "Datasheet" "~" (at 0 0 0) (effects (font (size 1.27 1.27))))
    (symbol "Base_0_1"
      (rectangle
        (start -1 -2)
        (end 1 2)
        (stroke (width 0.25) (type default))
        (fill (type none)))
      (curve
        (pts (xy -1 -1) (xy 0 1) (xy 1 -1))
        (stroke (width 0.1) (type default))
        (fill (type none))))
    (symbol "Base_1_1"
      (pin passive line
        (at 0 3 270)
        (length 1)
        (name "~" (effects (font (size 1 1))))
        (number "1" (effects (font (size 1 1)))))
      (pin passive inverted
        (at 0 -3 90)
        (length 1)
        (name "~" (effects (font (size 1 1))))
        (number "2" (effects (font (size 1 1)))))))
  (symbol "Child"
    (extends "Base")
    (property "Value" "Child" (at 0 0 0) (effects (font (size 1.27 1.27))))
    (property "Description" "Imported exact resistor" (at 0 0 0)
      (effects (font (size 1 1)) (hide yes))))
)
"#;

/// Footprint with a rotated SMD pad, a slotted drill, graphics and two transformed external models.
const FOOTPRINT: &str = r#"
(footprint "R_Test"
  (version 20241229)
  (generator kicad-footprint-generator)
  (layer "F.Cu")
  (fp_line
    (start -0.2 -0.5)
    (end 0.2 -0.5)
    (stroke (width 0.12) (type solid))
    (layer "F.SilkS"))
  (fp_rect
    (start -1.5 -0.75)
    (end 1.5 0.75)
    (stroke (width 0.05) (type solid))
    (fill no)
    (layer "F.CrtYd"))
  (fp_arc
    (start -0.5 0)
    (mid 0 0.5)
    (end 0.5 0)
    (stroke (width 0.1) (type solid))
    (layer "F.Fab"))
  (pad "1" smd roundrect
    (at -0.8 0 45)
    (size 0.8 0.95)
    (layers "F.Cu" "F.Mask" "F.Paste")
    (roundrect_rratio 0.25))
  (pad "2" thru_hole oval
    (at 0.8 0)
    (size 1.5 2.5)
    (drill oval 0.6 1.4)
    (layers "*.Cu" "*.Mask"))
  (model "${KICAD9_3DMODEL_DIR}/R_Test.step"
    (offset (xyz 1 2 3))
    (scale (xyz 1 2 0.5))
    (rotate (xyz 10 20 30)))
  (model "package://resistor/marking.obj"
    (offset (xyz -1 0 0.25))
    (scale (xyz 0.5 0.5 0.5))
    (rotate (xyz 0 0 180)))
)
"#;

/// Bind the imported resistor, symbol and footprint to distinct stable IDs for this fixture.
fn options() -> KiCadPartLibraryImportOptions {
    KiCadPartLibraryImportOptions::new(
        "resistor-test",
        DeviceModelId::new("resistor-test.model").unwrap(),
        DeviceModelKind::Resistor,
        SchematicSymbolDefinitionId::new("resistor-test.symbol").unwrap(),
        LandPatternId::new("resistor-test.footprint").unwrap(),
    )
}

/// Check retained geometry, omission records, model transforms and electrical lowering after placement.
#[test]
fn native_library_pair_imports_to_one_portable_part_and_checked_design() {
    let report =
        KiCadPartLibraryImportReport::from_str(SYMBOL_LIBRARY, "Child", FOOTPRINT, options())
            .unwrap();
    assert_eq!(report.part.model.pins.len(), 2);
    assert_eq!(report.part.symbol.as_ref().unwrap().units.len(), 1);
    assert_eq!(report.part.land_pattern.as_ref().unwrap().pads.len(), 2);
    assert_eq!(report.part.land_pattern.as_ref().unwrap().graphics.len(), 2);
    assert_eq!(
        report
            .symbol_properties
            .get("Description")
            .map(String::as_str),
        Some("Imported exact resistor")
    );
    assert!(!report.numeric_imports.is_empty());
    assert!(report.omissions.iter().any(|omission| matches!(
        omission,
        KiCadLibraryImportOmission::SymbolInheritanceFlattened { child, parent }
            if child == "Child" && parent == "Base"
    )));
    assert!(report.omissions.iter().any(|omission| matches!(
        omission,
        KiCadLibraryImportOmission::UnsupportedSymbolGraphic { primitive, .. }
            if primitive == "curve"
    )));
    assert!(report.omissions.iter().any(|omission| matches!(
        omission,
        KiCadLibraryImportOmission::UnsupportedFootprintGraphic { primitive, .. }
            if primitive == "fp_arc"
    )));
    let land_pattern = report.part.land_pattern.as_ref().unwrap();
    assert_eq!(land_pattern.pads[0].rotation_degrees, Real::from(-45));
    assert_eq!(land_pattern.pads[1].rotation_degrees, Real::zero());
    assert_eq!(
        land_pattern.pads[1].drill,
        Some(DrillShape::Slot {
            start: Point2::new(Real::zero(), -(Real::from(2) / Real::from(5)).unwrap()),
            end: Point2::new(Real::zero(), (Real::from(2) / Real::from(5)).unwrap()),
            width: (Real::from(3) / Real::from(5)).unwrap(),
        })
    );
    assert_eq!(land_pattern.models.len(), 2);
    let model = &land_pattern.models[0];
    assert_eq!(model.uri, "${KICAD9_3DMODEL_DIR}/R_Test.step");
    assert_eq!(model.format, hypercircuit::Pcb3dModelFormat::Step);
    assert_eq!(
        model.transform,
        hypercircuit::Pcb3dModelTransform {
            offset_x: Real::from(1),
            offset_y: Real::from(2),
            offset_z: Real::from(3),
            rotate_x_degrees: Real::from(10),
            rotate_y_degrees: Real::from(20),
            rotate_z_degrees: Real::from(30),
            scale_x: Real::from(1),
            scale_y: Real::from(2),
            scale_z: (Real::one() / Real::from(2)).unwrap(),
        }
    );
    assert_eq!(land_pattern.models[1].uri, "package://resistor/marking.obj");
    assert_eq!(
        land_pattern.models[1].format,
        hypercircuit::Pcb3dModelFormat::WavefrontObj
    );

    // The wildcard is expanded at import. The board must provide every selected layer.
    let mut front_only = options();
    front_only.copper_layers.remove("B.Cu");
    let single =
        KiCadPartLibraryImportReport::from_str(SYMBOL_LIBRARY, "Child", FOOTPRINT, front_only)
            .unwrap();
    for (report, two_sided) in [(&report, true), (&single, false)] {
        let land_pattern = report.part.land_pattern.as_ref().unwrap();
        assert_eq!(
            land_pattern.pads[1].copper_layers,
            if two_sided {
                vec![TraceLayer(0), TraceLayer(1)]
            } else {
                vec![TraceLayer(0)]
            }
        );
        let mut design = Design::new(
            "native-library-consumer",
            BoardOutline::rectangle(Real::from(10), Real::from(8))
                .expect("integer rectangle coordinates are strictly orderable"),
            PcbStackup::single_layer(Real::one(), None),
        )
        .unwrap();
        let ground = design.ground("GND").unwrap();
        let resistor = design.import_part(&report.part).unwrap();
        let instance = design
            .instantiate(
                &resistor,
                PartInstance::new("R1")
                    .parameter("resistance", Real::from(1_000), "ohm")
                    .symbol(SymbolUnitPlacement::new(
                        1,
                        SchematicPoint::new(Real::from(3), Real::from(3)),
                    ))
                    .at(Point2::new(Real::from(5), Real::from(4))),
            )
            .unwrap();
        design
            .connect(
                &ground,
                [instance.pin("1").unwrap(), instance.pin("2").unwrap()],
            )
            .unwrap();
        if two_sided {
            assert_eq!(
                design.check().layout.issues,
                [hypercircuit::LayoutValidationIssue::UnknownPadLayer {
                    land_pattern: land_pattern.id.clone(),
                    pad: land_pattern.pads[1].id.clone(),
                    layer: TraceLayer(1),
                }]
            );
            design.layout_mut().stackup =
                PcbStackup::two_layer(Real::one(), Real::one(), None, None);
        }
        let checked = design.finish().unwrap();
        assert_eq!(checked.circuit.lower_linear_devices().stamps.len(), 1);
        assert_eq!(checked.schematic.symbol_definitions.len(), 1);
        assert_eq!(checked.layout.land_patterns[0].graphics.len(), 2);
        assert_eq!(checked.layout.land_patterns[0].models.len(), 2);
    }
}

/// When the system libraries exist, validate the pin numbers and pad count of their 0603 resistor.
#[test]
fn installed_official_resistor_libraries_import_when_available() {
    let symbols = Path::new("/usr/share/kicad/symbols/Device.kicad_sym");
    let footprint =
        Path::new("/usr/share/kicad/footprints/Resistor_SMD.pretty/R_0603_1608Metric.kicad_mod");
    if !symbols.exists() || !footprint.exists() {
        return;
    }
    let report =
        KiCadPartLibraryImportReport::from_paths(symbols, "R", footprint, options()).unwrap();
    assert_eq!(
        report
            .part
            .model
            .pins
            .iter()
            .map(|pin| pin.pin.as_str())
            .collect::<Vec<_>>(),
        ["1", "2"]
    );
    assert_eq!(report.part.land_pattern.as_ref().unwrap().pads.len(), 2);
    report.part.validate().unwrap();
}

/// When the system libraries exist, validate the five-unit quad NAND symbol and its fourteen-pin DIP.
#[test]
fn installed_official_multipart_logic_and_dip_libraries_import_when_available() {
    let symbols = Path::new("/usr/share/kicad/symbols/74xx.kicad_sym");
    let footprint =
        Path::new("/usr/share/kicad/footprints/Package_DIP.pretty/DIP-14_W7.62mm.kicad_mod");
    if !symbols.exists() || !footprint.exists() {
        return;
    }
    let mut import_options = options();
    import_options.export_name = "74ls00-dip".into();
    import_options.model_kind = DeviceModelKind::Custom("quad NAND gate".into());
    let report =
        KiCadPartLibraryImportReport::from_paths(symbols, "74LS00", footprint, import_options)
            .unwrap();
    assert_eq!(report.part.symbol.as_ref().unwrap().units.len(), 5);
    assert_eq!(report.part.model.pins.len(), 14);
    assert_eq!(report.part.land_pattern.as_ref().unwrap().pads.len(), 14);
    report.part.validate().unwrap();
}

/// Repeated terminals retain distinct physical identifiers even if a suffix is authored.
#[test]
fn library_identity_repeated_pad_suffix_stays_unique() {
    let library = SYMBOL_LIBRARY.replace(r#"(number "2""#, r##"(number "1#2""##);
    let footprint = FOOTPRINT.replace(r#"(pad "2""#, r##"(pad "1#2""##).replace(
        r#"(model "${KICAD9_3DMODEL_DIR}"#,
        r#"(pad "1" smd rect (at 0 2) (size 1 1) (layers "F.Cu"))
        (model "${KICAD9_3DMODEL_DIR}"#,
    );
    let report =
        KiCadPartLibraryImportReport::from_str(&library, "Child", &footprint, options()).unwrap();
    let pattern = report.part.land_pattern.unwrap();
    assert_eq!(pattern.pads.len(), 3);
    assert_eq!(pattern.pin_map.len(), 3);
    assert_eq!(pattern.pin_map[2].pin.as_str(), "1");
    assert_ne!(pattern.pin_map[1].pad, pattern.pin_map[2].pad);
    assert_eq!(pattern.pin_map[1].pad.as_str(), "1#2");
}

/// No definition may overwrite the selected symbol by appearing later in the source.
#[test]
fn library_identity_duplicate_symbol_names_fail() {
    let duplicate = SYMBOL_LIBRARY.replace(
        r#"(symbol "Child""#,
        r#"(symbol "Child" (extends "Base")) (symbol "Child""#,
    );
    assert!(
        matches!(KiCadPartLibraryImportReport::from_str(&duplicate,"Child",FOOTPRINT,options()),
        Err(hypercircuit::KiCadLibraryImportError::DuplicateSymbol(name)) if name=="Child")
    );
}

/// Map outer and inner masks by name even when routing indices have a different order.
#[test]
fn kicad_layer_library_masks_are_not_interchangeable() {
    for (mask, indices) in [
        ("F&B.Cu", vec![0, 1]),
        ("*In.Cu", vec![2, 4]),
        ("*.Cu", vec![0, 1, 2, 4]),
    ] {
        let options = options()
            .copper_layer("In1.Cu", TraceLayer(4))
            .copper_layer("In2.Cu", TraceLayer(2));
        let report = KiCadPartLibraryImportReport::from_str(
            SYMBOL_LIBRARY,
            "Child",
            &FOOTPRINT.replace("*.Cu", mask),
            options,
        )
        .unwrap();
        let pattern = report.part.land_pattern.unwrap();
        assert_eq!(
            pattern.pads[1].copper_layers,
            indices.into_iter().map(TraceLayer).collect::<Vec<_>>()
        );
        assert!(
            !report
                .omissions
                .iter()
                .any(|o| matches!(o, KiCadLibraryImportOmission::UnsupportedCopperLayer { .. }))
        );
    }
}

/// Shared strict predicate witness for a structurally unresolved exact zero.
#[path = "support/symbolic.rs"]
mod symbolic;

/// Distinguish a strict comparison refusal from a proven invalid option.
#[test]
fn kicad_layer_option_errors_preserve_the_comparison() {
    let read = |opt| {
        KiCadPartLibraryImportReport::from_str(SYMBOL_LIBRARY, "Child", FOOTPRINT, opt).unwrap_err()
    };
    for stroke in [true, false] {
        let configure = |value| {
            if stroke {
                options().default_symbol_stroke_width(value)
            } else {
                options().minimum_symbol_body_extent(value)
            }
        };
        let unresolved = symbolic::symbolic_zero();
        let hyperlimit::PredicateOutcome::Unknown { needed, stage } = hyperlimit::compare_reals(
            &unresolved,
            &Real::zero(),
            hyperlimit::PredicatePolicy::STRICT,
        ) else {
            panic!("fixture requires an unresolved comparison");
        };
        let field = if stroke {
            "default_symbol_stroke_width"
        } else {
            "minimum_symbol_body_extent"
        };
        assert_eq!(
            read(configure(unresolved)),
            KiCadLibraryImportError::UndecidedComparison {
                field: field.into(),
                needed,
                stage,
            }
        );
        for invalid in [Real::zero(), Real::from(-1)] {
            assert!(matches!(
                read(configure(invalid)),
                KiCadLibraryImportError::InvalidOptions(_)
            ));
        }
    }
}

/// Preserve the validator's typed cause when a required pin has no physical pad.
#[test]
fn kicad_layer_missing_pin_retains_package_error() {
    use std::error::Error;
    let footprint = FOOTPRINT.replace(r#"(pad "2""#, r#"(pad """#);
    let error =
        KiCadPartLibraryImportReport::from_str(SYMBOL_LIBRARY, "Child", &footprint, options())
            .unwrap_err();
    assert!(
        matches!(error.source().and_then(|cause|cause.downcast_ref::<hypercircuit::PackageResolutionError>()),
        Some(hypercircuit::PackageResolutionError::InvalidArtifact(message)) if message.contains("omits required pin 2"))
    );
}

/// A standalone footprint has no placement to undo. Keep the file point,
/// convert the angle to native axes and retain the original numeric token.
#[test]
fn kicad_frame_library_text_preserves_anchor_and_signed_turn() {
    let footprint = FOOTPRINT.replace(
        "(fp_arc",
        r#"(fp_text user "mark" (at 1 2 -12.5) (layer "F.SilkS"))
      (fp_arc"#,
    );
    let report =
        KiCadPartLibraryImportReport::from_str(SYMBOL_LIBRARY, "Child", &footprint, options())
            .unwrap();
    let pattern = report.part.land_pattern.as_ref().unwrap();
    assert!(pattern.graphics.iter().any(|graphic|matches!(&graphic.primitive,
        hypercircuit::LandPatternGraphicPrimitive::Text {position,rotation_degrees,..}
        if *position==Point2::new(Real::one(),Real::from(2)) && *rotation_degrees=="12.5".parse::<Real>().unwrap())));
    assert!(
        report
            .numeric_imports
            .iter()
            .any(|row| row.source == "-12.5")
    );
}
