//! Metadata extraction, diagnostics and command order regressions.

use super::{
    GerberApertureUseKind, GerberAttributeDeleteTarget, GerberCoordinateFormat,
    GerberCoordinateOperationKind, GerberImagePolarity, GerberImageTransformKind,
    GerberInterpolationMode, GerberLayerMetadata, GerberMetadataIssueKind, GerberMirrorMode,
    GerberObjectMetadata, GerberQuadrantMode, GerberRegionEventKind, GerberStepRepeatEventKind,
    GerberUnits, parse_gerber_metadata, parse_gerber_metadata_report,
};
use crate::Scalar;
use crate::geometry::{SourceGridFacts, SourceUnit};
use proptest::prelude::*;

/// Check all projected file fields against the declared X2 strings.
#[test]
fn extracts_x2_file_function_and_file_polarity() {
    let metadata = parse_gerber_metadata(
        b"G04 header*\n%TF.FileFunction,Copper,L4,Bot,Signal*%\n%TF.FilePolarity,Positive*%\nM02*\n",
    );

    assert_eq!(
        metadata,
        GerberLayerMetadata {
            part: None,
            file_function: Some("Copper,L4,Bot,Signal".to_string()),
            file_polarity: Some("Positive".to_string()),
            same_coordinates: None,
            creation_date: None,
            generation_software: None,
            project_id: None,
            md5: None,
        }
    );
}

/// Legacy comments must supply the same file fields as extended declarations.
#[test]
fn extracts_standardized_comment_attributes_for_legacy_exports() {
    let metadata = parse_gerber_metadata(
        b"G04 #@! TF.Part,Array*\nG04 #@! TF.FileFunction,Soldermask,Top*\nG04 #@! TF.FilePolarity,Negative*\nG04 #@! TF.SameCoordinates,PX1*\nG04 #@! TF.CreationDate,2026-05-16T12:00:00Z*\nG04 #@! TF.GenerationSoftware,KiCad,KiCad,9.0*\nG04 #@! TF.ProjectId,Widget,550e8400-e29b-41d4-a716-446655440000,A*\nG04 #@! TF.MD5,d41d8cd98f00b204e9800998ecf8427e*\n",
    );

    assert_eq!(metadata.part.as_deref(), Some("Array"));
    assert_eq!(metadata.file_function.as_deref(), Some("Soldermask,Top"));
    assert_eq!(metadata.file_polarity.as_deref(), Some("Negative"));
    assert_eq!(metadata.same_coordinates.as_deref(), Some("PX1"));
    assert_eq!(
        metadata.creation_date.as_deref(),
        Some("2026-05-16T12:00:00Z")
    );
    assert_eq!(
        metadata.generation_software.as_deref(),
        Some("KiCad,KiCad,9.0")
    );
    assert_eq!(
        metadata.project_id.as_deref(),
        Some("Widget,550e8400-e29b-41d4-a716-446655440000,A")
    );
    assert_eq!(
        metadata.md5.as_deref(),
        Some("d41d8cd98f00b204e9800998ecf8427e")
    );
}

/// Distinguish an explicit shared-coordinate marker from an absent attribute.
#[test]
fn accepts_same_coordinates_without_identifier() {
    let metadata = parse_gerber_metadata(b"%TF.SameCoordinates*%\n");

    assert_eq!(metadata.same_coordinates.as_deref(), Some(""));
}

/// Retain the first file value even when a conflicting value is malformed.
#[test]
fn keeps_first_file_attribute_when_an_invalid_redefinition_appears() {
    let metadata = parse_gerber_metadata(
        b"%TF.FileFunction,Copper,L1,Top*%\n%TF.FileFunction,Copper,L2,Inr*%\n",
    );

    assert_eq!(metadata.file_function.as_deref(), Some("Copper,L1,Top"));
}

/// Required attributes without values cannot populate the convenience projection.
#[test]
fn ignores_missing_values_in_layer_metadata_projection() {
    let metadata = parse_gerber_metadata(b"%TF.FileFunction*%\n%TA.AperFunction,Conductor*%\n");

    assert_eq!(metadata, GerberLayerMetadata::default());
}

/// Exercise accepted units and coordinate formats alongside malformed setup declarations.
#[test]
fn extracts_and_validates_image_setup_commands() {
    let report = parse_gerber_metadata_report(
        b"%MOMM*%\n%FSLAX46Y46*%\n%MOIN*%\n%FSLAX45Y45*%\n%MOYD*%\n%FS*%\n%FSLAX36Y46*%\n",
    );

    assert_eq!(report.image_setup.units, Some(GerberUnits::Millimeters));
    assert_eq!(
        report.image_setup.coordinate_format,
        Some(GerberCoordinateFormat {
            integer_digits: 4,
            decimal_digits: 6
        })
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 3
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::ConflictingImageCommand { command, duplicate, .. }
                    if command == "MO" && duplicate == "IN"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 4
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidImageCommandValue { command, value }
                    if command == "FS" && value == "LAX45Y45"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 5
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidImageCommandValue { command, value }
                    if command == "MO" && value == "YD"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 6
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingImageCommandValue { command }
                    if command == "FS"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 7
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidImageCommandValue { command, value }
                    if command == "FS" && value == "LAX36Y46"
            )
    }));
}

/// Equal setup repeats should have their own diagnostics distinct from conflicts.
#[test]
fn reports_duplicate_image_setup_commands() {
    let report = parse_gerber_metadata_report(b"%MOMM*%\n%MOMM*%\n%FSLAX36Y36*%\n%FSLAX36Y36*%\n");

    assert_eq!(report.issues.len(), 2);
    assert!(matches!(
        &report.issues[0].kind,
        GerberMetadataIssueKind::DuplicateImageCommand { command, value }
            if command == "MO" && value == "MM"
    ));
    assert!(matches!(
        &report.issues[1].kind,
        GerberMetadataIssueKind::DuplicateImageCommand { command, value }
            if command == "FS" && value == "LAX36Y36"
    ));
}

/// Check accepted templates and reject malformed dimensions and reserved D-codes.
#[test]
fn extracts_and_validates_aperture_definitions() {
    let report = parse_gerber_metadata_report(
        b"%ADD10C,0.5*%\n%ADD11R,1.0X0.5X0.2*%\n%ADD12O,1.0X0.5*%\n%ADD13P,1.2X6X45X0.2*%\n%ADD14MACRO_NAME,1X2*%\n%ADD9C,0.5*%\n%ADD15R,1.0*%\n%ADD16P,1.0X2*%\n%ADD17C,0.5X0*%\n%ADD*%\n",
    );

    assert_eq!(report.aperture_definitions.len(), 5);
    assert_eq!(report.aperture_definitions[0].d_code, 10);
    assert_eq!(report.aperture_definitions[0].template, "C");
    assert_eq!(
        report.aperture_definitions[0].parameters.as_deref(),
        Some("0.5")
    );
    assert_eq!(report.aperture_definitions[4].template, "MACRO_NAME");
    assert!(report.issues.iter().any(|issue| {
        issue.line == 6
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidApertureDefinitionValue { command, value }
                    if command == "ADD" && value == "9C,0.5"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 7
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidApertureDefinitionValue { command, value }
                    if command == "ADD" && value == "15R,1.0"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 8
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidApertureDefinitionValue { command, value }
                    if command == "ADD" && value == "16P,1.0X2"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 9
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidApertureDefinitionValue { command, value }
                    if command == "ADD" && value == "17C,0.5X0"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 10
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingApertureDefinitionValue { command }
                    if command == "ADD"
            )
    }));
}

/// Keep the first macro body and distinguish duplicates, conflicts and bad statements.
#[test]
fn extracts_and_validates_aperture_macros() {
    let report = parse_gerber_metadata_report(
        b"%AMTHERM*1,1,0.5,0,0,0*20,1,0.1,0,0,1,1,0*%\n%AMTHERM*1,1,0.5,0,0,0*20,1,0.1,0,0,1,1,0*%\n%AMTHERM*1,1,0.6,0,0,0*%\n%AM*%\n%AMBAD*99,1,2*%\n",
    );

    assert_eq!(report.aperture_macros.len(), 1);
    assert_eq!(report.aperture_macros[0].name, "THERM");
    assert_eq!(report.aperture_macros[0].primitive_count, 2);
    assert!(report.issues.iter().any(|issue| {
        issue.line == 2
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::DuplicateApertureMacro { name } if name == "THERM"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 3
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::ConflictingApertureMacro { name, .. }
                    if name == "THERM"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 4
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingApertureMacroValue { command }
                    if command == "AM"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 5
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidApertureMacroValue { command, value }
                    if command == "AM" && value == "BAD*99,1,2"
            )
    }));
}

/// Distinguish repeated aperture definitions from attempts to change the template.
#[test]
fn reports_duplicate_and_conflicting_aperture_definitions() {
    let report = parse_gerber_metadata_report(b"%ADD10C,0.5*%\n%ADD10C,0.5*%\n%ADD10R,0.5X0.5*%\n");

    assert_eq!(report.aperture_definitions.len(), 1);
    assert!(matches!(
        &report.issues[0].kind,
        GerberMetadataIssueKind::DuplicateApertureDefinition { d_code }
            if *d_code == 10
    ));
    assert!(matches!(
        &report.issues[1].kind,
        GerberMetadataIssueKind::ConflictingApertureDefinition {
            d_code,
            first,
            duplicate,
        } if *d_code == 10 && first == "C,0.5" && duplicate == "R,0.5X0.5"
    ));
}

/// Follow D-code selection across draws, moves and flashes while preserving coordinate text.
#[test]
fn extracts_aperture_selections_and_operations() {
    let report = parse_gerber_metadata_report(
        b"%MOMM*%\n%FSLAX46Y46*%\n%ADD10C,0.5*%\nD10*\nX0Y0D02*\nX10Y0D01*\nX10Y10D03*\nD11*\n",
    );

    assert_eq!(
        report
            .aperture_uses
            .iter()
            .map(|use_record| (use_record.d_code, use_record.kind))
            .collect::<Vec<_>>(),
        vec![
            (10, GerberApertureUseKind::Select),
            (10, GerberApertureUseKind::Draw),
            (10, GerberApertureUseKind::Flash),
        ]
    );
    assert_eq!(
        report
            .coordinate_operations
            .iter()
            .map(|operation| (
                operation.line,
                operation.kind,
                operation.x.as_deref(),
                operation.y.as_deref(),
            ))
            .collect::<Vec<_>>(),
        vec![
            (5, GerberCoordinateOperationKind::Move, Some("0"), Some("0")),
            (
                6,
                GerberCoordinateOperationKind::Draw,
                Some("10"),
                Some("0")
            ),
            (
                7,
                GerberCoordinateOperationKind::Flash,
                Some("10"),
                Some("10")
            ),
        ]
    );
    assert!(
        report
            .coordinate_operations
            .iter()
            .all(|operation| operation.grid
                == SourceGridFacts::source_grid(SourceUnit::Gerber, 1_000_000)),
        "Gerber operations should retain the active fixed-coordinate source grid"
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 8
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::UndefinedApertureSelection { d_code }
                    if *d_code == 11
            )
    }));
}

/// Emit a missing-aperture issue per exposure without a selection.
#[test]
fn reports_draw_or_flash_before_current_aperture() {
    let report = parse_gerber_metadata_report(b"X0Y0D03*\nX1Y1D01*\n");

    assert_eq!(report.aperture_uses.len(), 0);
    assert!(report.issues.iter().any(|issue| {
        issue.line == 1
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingCurrentAperture { operation }
                    if operation == "D03"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 2
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingCurrentAperture { operation }
                    if operation == "D01"
            )
    }));
}

/// Preserve polarity changes and separate absent values from unknown ones.
#[test]
fn extracts_and_validates_image_polarity_commands() {
    let report = parse_gerber_metadata_report(b"%LPD*%\n%LPC*%\n%LP*%\n%LPX*%\n");

    assert_eq!(
        report
            .polarity_changes
            .iter()
            .map(|change| change.polarity)
            .collect::<Vec<_>>(),
        vec![GerberImagePolarity::Dark, GerberImagePolarity::Clear]
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 3
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingPolarityCommandValue { command }
                    if command == "LP"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 4
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidPolarityCommandValue { command, value }
                    if command == "LP" && value == "X"
            )
    }));
}

/// Check mirror modes, signed rotation and positive scale with invalid transitions.
#[test]
fn extracts_and_validates_image_transform_commands() {
    let report = parse_gerber_metadata_report(
        b"%LMN*%\n%LMX*%\n%LMY*%\n%LMXY*%\n%LR90*%\n%LS0.5*%\n%LMZ*%\n%LRnan*%\n%LS0*%\n%LM*%\n",
    );

    assert_eq!(
        report
            .image_transforms
            .iter()
            .map(|transform| (transform.line, transform.kind.clone()))
            .collect::<Vec<_>>(),
        vec![
            (1, GerberImageTransformKind::Mirror(GerberMirrorMode::None)),
            (2, GerberImageTransformKind::Mirror(GerberMirrorMode::X)),
            (3, GerberImageTransformKind::Mirror(GerberMirrorMode::Y)),
            (4, GerberImageTransformKind::Mirror(GerberMirrorMode::XY)),
            (5, GerberImageTransformKind::Rotation(Scalar::from(90))),
            (6, GerberImageTransformKind::Scale("0.5".parse().unwrap()),),
        ]
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 7
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidImageCommandValue { command, value }
                    if command == "LM" && value == "Z"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 8
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidImageCommandValue { command, value }
                    if command == "LR" && value == "nan"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 9
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidImageCommandValue { command, value }
                    if command == "LS" && value == "0"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 10
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingImageCommandValue { command }
                    if command == "LM"
            )
    }));
}

/// Keep nested and stray region events and report the original unclosed start.
#[test]
fn extracts_and_validates_region_mode_commands() {
    let report =
        parse_gerber_metadata_report(b"G36*\nX0Y0D02*\nX10Y0D01*\nG37*\nG37*\nG36*\nG36*\n");

    assert_eq!(
        report
            .region_events
            .iter()
            .map(|event| (event.line, event.kind))
            .collect::<Vec<_>>(),
        vec![
            (1, GerberRegionEventKind::Start),
            (4, GerberRegionEventKind::End),
            (5, GerberRegionEventKind::End),
            (6, GerberRegionEventKind::Start),
            (7, GerberRegionEventKind::Start),
        ]
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 5 && matches!(&issue.kind, GerberMetadataIssueKind::UnmatchedRegionEnd)
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 7
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::NestedRegion { open_line } if *open_line == 6
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 6
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::UnterminatedRegion { open_line } if *open_line == 6
            )
    }));
}

/// Record standalone and prefixed mode changes alongside the affected operations.
#[test]
fn extracts_interpolation_and_quadrant_mode_commands() {
    let report =
        parse_gerber_metadata_report(b"G01*\nG75*\nG02X1Y1I0J1D01*\nG03X0Y0I-1J0D01*\nG74*\n");

    assert_eq!(
        report
            .interpolation_events
            .iter()
            .map(|event| (event.line, event.mode))
            .collect::<Vec<_>>(),
        vec![
            (1, GerberInterpolationMode::Linear),
            (3, GerberInterpolationMode::ClockwiseCircular),
            (4, GerberInterpolationMode::CounterClockwiseCircular),
        ]
    );
    assert_eq!(
        report
            .quadrant_events
            .iter()
            .map(|event| (event.line, event.mode))
            .collect::<Vec<_>>(),
        vec![
            (2, GerberQuadrantMode::Multi),
            (5, GerberQuadrantMode::Single),
        ]
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 3
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingCurrentAperture { operation }
                    if operation == "D01"
            )
    }));
    let clockwise_arc = report
        .coordinate_operations
        .iter()
        .find(|operation| operation.line == 3)
        .expect("clockwise arc operation should be preserved");
    assert_eq!(clockwise_arc.i.as_deref(), Some("0"));
    assert_eq!(clockwise_arc.j.as_deref(), Some("1"));
}

/// Verify repeat counts, distances and diagnostics for malformed or unbalanced blocks.
#[test]
fn extracts_and_validates_step_repeat_commands() {
    let report = parse_gerber_metadata_report(
        b"%SRX2Y3I1.25J2.5*%\n%SR*%\n%SR*%\n%SRX0Y1I0J0*%\n%SRX2Y2I0J0*%\n%SRX3Y3I1J1*%\n",
    );

    assert_eq!(report.step_repeat_events.len(), 5);
    assert!(matches!(
        &report.step_repeat_events[0].kind,
        GerberStepRepeatEventKind::Start {
            x_repeats,
            y_repeats,
            x_step,
            y_step,
        } if *x_repeats == 2
            && *y_repeats == 3
            && x_step == &"1.25".parse::<Scalar>().unwrap()
            && y_step == &"2.5".parse::<Scalar>().unwrap()
    ));
    assert!(matches!(
        &report.step_repeat_events[1].kind,
        GerberStepRepeatEventKind::End
    ));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 3 && matches!(&issue.kind, GerberMetadataIssueKind::UnmatchedStepRepeatEnd)
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 4
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidStepRepeatCommandValue { command, value }
                    if command == "SR" && value == "X0Y1I0J0"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 6
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::NestedStepRepeat { open_line } if *open_line == 5
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 5
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::UnterminatedStepRepeat { open_line }
                    if *open_line == 5
            )
    }));
}

/// Keep common pad and drill qualifiers and diagnose missing or invalid intent.
#[test]
fn extracts_and_validates_aperture_function_attributes() {
    let report = parse_gerber_metadata_report(
        b"%TA.AperFunction,Conductor*%\n%TA.AperFunction,SMDPad,CuDef*%\nG04 #@! TA.AperFunction,ViaDrill,IVa*\n%TA.AperFunction,BGAPad*%\n%TA.AperFunction,OtherDrill*%\n%TA.AperFunction*%\n",
    );

    assert_eq!(
        report
            .aperture_functions
            .iter()
            .map(|function| function.function.as_str())
            .collect::<Vec<_>>(),
        vec![
            "Conductor",
            "SMDPad,CuDef",
            "ViaDrill,IVa",
            "BGAPad",
            "OtherDrill"
        ]
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 4
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidApertureAttributeValue { attribute, value }
                    if attribute == "TA.AperFunction" && value == "BGAPad"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 5
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidApertureAttributeValue { attribute, value }
                    if attribute == "TA.AperFunction" && value == "OtherDrill"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 6
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingApertureAttributeValue { attribute }
                    if attribute == "TA.AperFunction"
            )
    }));
}

/// Preserve net lists, component references and pin markers with field-level diagnostics.
#[test]
fn extracts_and_validates_object_net_component_and_pin_attributes() {
    let report = parse_gerber_metadata_report(
        b"%TO.N,GND*%\n%TO.N,*%\n%TO.N,USB_P,USB_N*%\nG04 #@! TO.C,U3*\n%TO.P,U3,7*%\n%TO.P,U4,*%\n%TO.N,GND,*%\n%TO.C,*%\n%TO.P,,1*%\n%TO.N*%\n",
    );

    assert_eq!(
        report.object_attributes,
        vec![
            GerberObjectMetadata::Net {
                line: 1,
                nets: vec!["GND".to_string()]
            },
            GerberObjectMetadata::Net {
                line: 2,
                nets: vec!["".to_string()]
            },
            GerberObjectMetadata::Net {
                line: 3,
                nets: vec!["USB_P".to_string(), "USB_N".to_string()]
            },
            GerberObjectMetadata::Component {
                line: 4,
                refdes: "U3".to_string()
            },
            GerberObjectMetadata::Pin {
                line: 5,
                refdes: "U3".to_string(),
                pin: Some("7".to_string())
            },
            GerberObjectMetadata::Pin {
                line: 6,
                refdes: "U4".to_string(),
                pin: None
            },
            GerberObjectMetadata::Net {
                line: 7,
                nets: vec!["GND".to_string(), "".to_string()]
            },
        ]
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 7
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidObjectAttributeValue { attribute, value }
                    if attribute == "TO.N" && value == "GND,"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 8
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidObjectAttributeValue { attribute, value }
                    if attribute == "TO.C" && value.is_empty()
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 9
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidObjectAttributeValue { attribute, value }
                    if attribute == "TO.P" && value == ",1"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 10
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingObjectAttributeValue { attribute }
                    if attribute == "TO.N"
            )
    }));
}

/// Require an attribute boundary after a short X2 name before interpreting object fields.
#[test]
fn x3_component_attributes_do_not_alias_shorter_x2_object_names() {
    let report = parse_gerber_metadata_report(
        b"%TO.C,U3*%\n%TO.CFtp,QFN-32*%\n%TO.CMnt,SMD*%\n%TO.CRot,90.0*%\n%TO.P,U3,7*%\n",
    );

    assert!(report.issues.is_empty(), "{:?}", report.issues);
    assert_eq!(
        report.object_attributes,
        vec![
            GerberObjectMetadata::Component {
                line: 1,
                refdes: "U3".to_string()
            },
            GerberObjectMetadata::Pin {
                line: 5,
                refdes: "U3".to_string(),
                pin: Some("7".to_string())
            }
        ]
    );
}

/// Retain named and global deletions while rejecting malformed targets.
#[test]
fn extracts_and_validates_attribute_delete_commands() {
    let report = parse_gerber_metadata_report(b"%TD*%\n%TD.N*%\nG04 #@! TD.C\n%TDN*%\n%TD.*%\n");

    assert_eq!(
        report
            .attribute_deletes
            .iter()
            .map(|delete| (delete.line, delete.target.clone()))
            .collect::<Vec<_>>(),
        vec![
            (1, GerberAttributeDeleteTarget::All),
            (2, GerberAttributeDeleteTarget::Named(".N".to_string())),
            (3, GerberAttributeDeleteTarget::Named(".C".to_string())),
        ]
    );
    assert!(report.issues.iter().any(|issue| {
        issue.line == 4
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidAttributeDeleteValue { command, value }
                    if command == "TD" && value == "N"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 5
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidAttributeDeleteValue { command, value }
                    if command == "TD" && value == "."
            )
    }));
    assert!(
        report.issues.iter().any(|issue| {
            issue
                .message()
                .contains("attribute-delete command TD has non-standard value")
        }),
        "invalid attribute delete should have a human-readable diagnostic"
    );
}

/// Check that empty mandatory file attributes each yield an issue at their own line.
#[test]
fn reports_missing_required_attribute_values() {
    let report = parse_gerber_metadata_report(
        b"%TF.Part*%\n%TF.FileFunction*%\n%TF.FilePolarity,%\n%TF.CreationDate*%\n%TF.GenerationSoftware,%\n%TF.ProjectId,%\n%TF.MD5,%\n",
    );

    assert_eq!(report.metadata, GerberLayerMetadata::default());
    assert_eq!(report.issues.len(), 7);
    assert!(report.issues.iter().any(|issue| {
        issue.line == 1
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingFileAttributeValue { attribute }
                    if attribute == "TF.Part"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 2
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingFileAttributeValue { attribute }
                    if attribute == "TF.FileFunction"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 3
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingFileAttributeValue { attribute }
                    if attribute == "TF.FilePolarity"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 4
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingFileAttributeValue { attribute }
                    if attribute == "TF.CreationDate"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 5
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingFileAttributeValue { attribute }
                    if attribute == "TF.GenerationSoftware"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 6
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingFileAttributeValue { attribute }
                    if attribute == "TF.ProjectId"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 7
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::MissingFileAttributeValue { attribute }
                    if attribute == "TF.MD5"
            )
    }));
}

/// Detect duplicate and conflicting declarations without overwriting earlier evidence.
#[test]
fn reports_duplicate_and_conflicting_redefinitions() {
    let report = parse_gerber_metadata_report(
        b"%TF.FileFunction,Copper,L1,Top*%\n%TF.FileFunction,Copper,L1,Top*%\n%TF.FileFunction,Copper,L2,Inr*%\n",
    );

    assert_eq!(
        report.metadata.file_function.as_deref(),
        Some("Copper,L1,Top")
    );
    assert_eq!(report.issues.len(), 2);
    assert!(matches!(
        &report.issues[0].kind,
        GerberMetadataIssueKind::DuplicateFileAttribute { attribute, value }
            if attribute == "TF.FileFunction" && value == "Copper,L1,Top"
    ));
    assert!(matches!(
        &report.issues[1].kind,
        GerberMetadataIssueKind::ConflictingFileAttribute {
            attribute,
            first,
            duplicate,
        } if attribute == "TF.FileFunction"
            && first == "Copper,L1,Top"
            && duplicate == "Copper,L2,Inr"
    ));
}

/// Preserve unusual file values together with the warning for each failed validation.
#[test]
fn reports_non_standard_file_attributes_without_dropping_metadata() {
    let report = parse_gerber_metadata_report(
        b"%TF.Part,Other*%\n%TF.FileFunction,Copper,Top*%\n%TF.FilePolarity,Inverted*%\n%TF.CreationDate,2026-02-30T08:00:00Z*%\n%TF.GenerationSoftware,KiCad,OnlyTwoFields*%\n%TF.ProjectId,Widget,not-a-guid,A*%\n%TF.MD5,not-a-digest*%\n%TF.Part,Array*%\n",
    );

    assert_eq!(report.metadata.part.as_deref(), Some("Other"));
    assert_eq!(report.metadata.file_function.as_deref(), Some("Copper,Top"));
    assert_eq!(report.metadata.file_polarity.as_deref(), Some("Inverted"));
    assert_eq!(
        report.metadata.creation_date.as_deref(),
        Some("2026-02-30T08:00:00Z")
    );
    assert_eq!(
        report.metadata.generation_software.as_deref(),
        Some("KiCad,OnlyTwoFields")
    );
    assert_eq!(
        report.metadata.project_id.as_deref(),
        Some("Widget,not-a-guid,A")
    );
    assert_eq!(report.metadata.md5.as_deref(), Some("not-a-digest"));
    assert_eq!(report.issues.len(), 8);
    assert!(report.issues.iter().any(|issue| {
        issue.line == 1
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value }
                    if attribute == "TF.Part" && value == "Other"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 2
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value }
                    if attribute == "TF.FileFunction" && value == "Copper,Top"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 3
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value }
                    if attribute == "TF.FilePolarity" && value == "Inverted"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 4
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value }
                    if attribute == "TF.CreationDate" && value == "2026-02-30T08:00:00Z"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 5
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value }
                    if attribute == "TF.GenerationSoftware" && value == "KiCad,OnlyTwoFields"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 6
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value }
                    if attribute == "TF.ProjectId" && value == "Widget,not-a-guid,A"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 7
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value }
                    if attribute == "TF.MD5" && value == "not-a-digest"
            )
    }));
    assert!(report.issues.iter().any(|issue| {
        issue.line == 8
            && matches!(
                &issue.kind,
                GerberMetadataIssueKind::ConflictingFileAttribute { attribute, .. }
                    if attribute == "TF.Part"
            )
    }));
}

/// Admit the file-function forms that downstream manifest role inference recognizes.
#[test]
fn accepts_standard_file_function_forms_used_by_manifest_roles() {
    let report = parse_gerber_metadata_report(
        b"%TF.FileFunction,Copper,L1,Top*%\n%TF.FileFunction,Copper,L2,Inr*%\n%TF.FileFunction,Soldermask,Bot*%\n%TF.FileFunction,Paste,Top*%\n%TF.FileFunction,Legend,Bot*%\n%TF.FileFunction,Profile,NP*%\n%TF.FileFunction,Glue,Top*%\n",
    );

    assert!(report.issues.iter().all(|issue| !matches!(
        &issue.kind,
        GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, .. }
            if attribute == "TF.FileFunction"
    )));
}

/// Identify copper and companion layers lacking required layer or side information.
#[test]
fn reports_file_function_values_missing_required_role_fields() {
    let report = parse_gerber_metadata_report(
        b"%TF.FileFunction,Copper,L1*%\n%TF.FileFunction,Soldermask,Inr*%\n%TF.FileFunction,Paste,Top,Extra*%\n%TF.FileFunction,Legend*%\n",
    );

    let invalid_values = report
        .issues
        .iter()
        .filter_map(|issue| match &issue.kind {
            GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value }
                if attribute == "TF.FileFunction" =>
            {
                Some(value.as_str())
            }
            _ => None,
        })
        .collect::<Vec<_>>();

    assert_eq!(
        invalid_values,
        vec!["Copper,L1", "Soldermask,Inr", "Paste,Top,Extra", "Legend"]
    );
}

/// Check software triplets and project identifiers using accepted GUID layouts.
#[test]
fn accepts_standard_project_id_and_generation_software_values() {
    let report = parse_gerber_metadata_report(
        b"%TF.GenerationSoftware,Ucamco,UcamX,2017.04*%\n%TF.ProjectId,My PCB,f81d4fae-7dec-11d0-a765-00a0c91e6bf6,2*%\n%TF.ProjectId,My PCB,f81d4fae-7dec-11d0-a765-00a0c91e6bf6,2*%\n",
    );

    assert_eq!(
        report.metadata.generation_software.as_deref(),
        Some("Ucamco,UcamX,2017.04")
    );
    assert_eq!(
        report.metadata.project_id.as_deref(),
        Some("My PCB,f81d4fae-7dec-11d0-a765-00a0c91e6bf6,2")
    );
    assert!(matches!(
        &report.issues[0].kind,
        GerberMetadataIssueKind::DuplicateFileAttribute { attribute, .. }
            if attribute == "TF.ProjectId"
    ));
    assert_eq!(report.issues.len(), 1);
}

/// Exercise user-facing wording on representative setup, image and attribute issues.
#[test]
fn issue_messages_are_human_readable() {
    let report = parse_gerber_metadata_report(b"%TF.FilePolarity*%\n");

    assert!(
        report.issues[0]
            .message()
            .contains("TF.FilePolarity is missing")
    );
    let report = parse_gerber_metadata_report(b"%TF.FilePolarity,Clear*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("TF.FilePolarity has non-standard value")
    );
    let report = parse_gerber_metadata_report(b"%TA.AperFunction*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("TA.AperFunction is missing")
    );
    let report = parse_gerber_metadata_report(b"%TO.C*%\n");
    assert!(report.issues[0].message().contains("TO.C is missing"));
    let report = parse_gerber_metadata_report(b"%TO.P,,1*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("TO.P has non-standard value")
    );
    let report = parse_gerber_metadata_report(b"%MO*%\n");
    assert!(report.issues[0].message().contains("MO is missing"));
    let report = parse_gerber_metadata_report(b"%FSLAX35Y35*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("FS has non-standard value")
    );
    let report = parse_gerber_metadata_report(b"%ADD*%\n");
    assert!(report.issues[0].message().contains("ADD is missing"));
    let report = parse_gerber_metadata_report(b"%ADD9C,0.5*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("ADD has non-standard value")
    );
    let report = parse_gerber_metadata_report(b"%AM*%\n");
    assert!(report.issues[0].message().contains("AM is missing"));
    let report = parse_gerber_metadata_report(b"%AMBAD*99,1,2*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("AM has non-standard value")
    );
    let report = parse_gerber_metadata_report(
        b"%AMM*1,1,0.5,0,0,0*%\n%AMM*1,1,0.5,0,0,0*%\n%AMM*1,1,0.6,0,0,0*%\n",
    );
    assert!(
        report.issues[0]
            .message()
            .contains("is repeated with the same body")
    );
    assert!(report.issues[1].message().contains("is redefined"));
    let report = parse_gerber_metadata_report(b"D99*\n");
    assert!(
        report.issues[0]
            .message()
            .contains("selects undefined aperture")
    );
    let report = parse_gerber_metadata_report(b"X0Y0D03*\n");
    assert!(
        report.issues[0]
            .message()
            .contains("requires a current aperture")
    );
    let report = parse_gerber_metadata_report(b"%LP*%\n");
    assert!(report.issues[0].message().contains("LP is missing"));
    let report = parse_gerber_metadata_report(b"%LPX*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("LP has non-standard value")
    );
    let report = parse_gerber_metadata_report(b"G37*\n");
    assert!(
        report.issues[0]
            .message()
            .contains("without an active region")
    );
    let report = parse_gerber_metadata_report(b"G36*\nG36*\n");
    assert!(report.issues[0].message().contains("is still active"));
    assert!(
        report.issues[1]
            .message()
            .contains("is not closed before end of file")
    );
    let report = parse_gerber_metadata_report(b"%SRX0Y1I0J0*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("SR has non-standard value")
    );
    let report = parse_gerber_metadata_report(b"%SR*%\n");
    assert!(
        report.issues[0]
            .message()
            .contains("without an active repeat block")
    );
    let report = parse_gerber_metadata_report(b"%SRX1Y1I0J0*%\n%SRX1Y1I1J1*%\n");
    assert!(report.issues[0].message().contains("is still active"));
    assert!(
        report.issues[1]
            .message()
            .contains("is not closed before end of file")
    );
}

proptest! {
    /// Bound arbitrary byte input to 4095 bytes and include invalid UTF-8 in panic checks.
    #[test]
    fn bounded_arbitrary_gerber_metadata_never_panics(
        bytes in proptest::collection::vec(any::<u8>(), 0..4096)
    ) {
        let _ = parse_gerber_metadata_report(&bytes);
    }
}

/// A definition or coordinate format cannot supply evidence for an earlier operation.
#[test]
fn declarations_take_effect_only_at_their_source_position() {
    let r = parse_gerber_metadata_report(b"D10*X00Y-1D02*%FSLAX46Y46*%%ADD10C,1*%D10*X+02D03*");
    assert_eq!(r.issues.len(), 1);
    assert_eq!(
        r.issues[0].kind,
        GerberMetadataIssueKind::UndefinedApertureSelection { d_code: 10 }
    );
    assert_eq!(r.coordinate_operations.len(), 2);
    let [before, after] = &r.coordinate_operations[..] else {
        unreachable!()
    };
    assert_eq!(before.grid, SourceGridFacts::UNKNOWN);
    assert_eq!(before.y.as_deref(), Some("-1"));
    assert_eq!(
        after.grid,
        SourceGridFacts::source_grid(SourceUnit::Gerber, 1_000_000)
    );
    assert_eq!(after.x.as_deref(), Some("+02"));
    assert_eq!(
        r.aperture_uses
            .iter()
            .map(|a| (a.line, a.d_code, a.kind))
            .collect::<Vec<_>>(),
        [
            (1, 10, GerberApertureUseKind::Select),
            (1, 10, GerberApertureUseKind::Flash)
        ]
    );
}

/// Legacy attributes participate in first-definition order. Other comments have no state.
#[test]
fn comments_cannot_inject_setup_or_drawing_commands() {
    let r = parse_gerber_metadata_report(
        b"G04 #@! TF.Part,Single*%TF.Part,Array*%\nG04 %TF.FilePolarity,Negative*G4 X2D03*\nG04 #@! MOMM*G04 #@! ADD10C,1*",
    );
    assert_eq!(r.metadata.part.as_deref(), Some("Single"));
    assert!(r.metadata.file_polarity.is_none());
    assert_eq!(r.image_setup.units, None);
    assert!(r.aperture_definitions.is_empty());
    assert!(r.coordinate_operations.is_empty());
    assert_eq!(r.issues.len(), 1);
    assert_eq!(r.issues[0].line, 1);
}

/// A region needs no current aperture. A later stroke still needs one.
#[test]
fn region_contours_are_coordinates_without_strokes() {
    for selected in [false, true] {
        let prefix = if selected { "%ADD10C,1*%\nD10*\n" } else { "" };
        let source = format!("{prefix}G36*X0Y0D02*X1Y0D01*X0Y1D01*X0Y0D01*G37*\nX2D01*");
        let r = parse_gerber_metadata_report(source.as_bytes());
        assert_eq!(r.coordinate_operations.len(), 5);
        assert_eq!(r.region_events.len(), 2);
        if selected {
            assert!(r.issues.is_empty());
            assert_eq!(
                r.aperture_uses
                    .iter()
                    .map(|a| (a.line, a.kind))
                    .collect::<Vec<_>>(),
                [
                    (2, GerberApertureUseKind::Select),
                    (4, GerberApertureUseKind::Draw)
                ]
            );
        } else {
            assert!(r.aperture_uses.is_empty());
            assert_eq!(r.issues.len(), 1);
            assert_eq!(r.issues[0].line, 2);
            assert_eq!(
                r.issues[0].kind,
                GerberMetadataIssueKind::MissingCurrentAperture {
                    operation: "D01".into()
                }
            );
        }
    }
}

/// A failed selection breaks provenance until another successful selection.
#[test]
fn undefined_selection_cannot_reuse_an_earlier_aperture() {
    let r = parse_gerber_metadata_report(b"%ADD10C,1*%\nD10*D99*X1D03*\nG54D10*D03*");
    assert_eq!(r.issues.len(), 2);
    assert_eq!(
        r.issues[0].kind,
        GerberMetadataIssueKind::UndefinedApertureSelection { d_code: 99 }
    );
    assert_eq!(
        r.issues[1].kind,
        GerberMetadataIssueKind::MissingCurrentAperture {
            operation: "D03".into()
        }
    );
    assert_eq!(r.coordinate_operations.len(), 2);
    assert_eq!(r.coordinate_operations[1].x, None);
    assert_eq!(
        r.aperture_uses
            .iter()
            .map(|a| (a.line, a.d_code, a.kind))
            .collect::<Vec<_>>(),
        [
            (2, 10, GerberApertureUseKind::Select),
            (3, 10, GerberApertureUseKind::Select),
            (3, 10, GerberApertureUseKind::Flash)
        ]
    );
}

/// A modal flash retains absent axes and combined mode prefixes preserve both events.
#[test]
fn packed_modes_and_current_point_operations_retain_raw_fields() {
    let r = parse_gerber_metadata_report(b"%ADD10C,1*%\nD10*X1Y2D02*D03*G75G02I-001J+10D01*");
    assert!(r.issues.is_empty());
    assert_eq!(
        r.interpolation_events[0].mode,
        GerberInterpolationMode::ClockwiseCircular
    );
    assert_eq!(r.quadrant_events[0].mode, GerberQuadrantMode::Multi);
    assert_eq!(r.coordinate_operations.len(), 3);
    let flash = &r.coordinate_operations[1];
    assert_eq!(flash.kind, GerberCoordinateOperationKind::Flash);
    assert_eq!(
        (&flash.x, &flash.y, &flash.i, &flash.j),
        (&None, &None, &None, &None)
    );
    assert_eq!(r.coordinate_operations[2].i.as_deref(), Some("-001"));
    assert_eq!(r.coordinate_operations[2].j.as_deref(), Some("+10"));
}

/// Text beyond end of file cannot close pending scopes or publish more metadata.
#[test]
fn end_of_file_finalizes_open_scopes_once() {
    let r = parse_gerber_metadata_report(b"%SRX2Y1I1J0*%\nG36*M02*G37*\n%SR*%%MOMM*%\nX0D01*");
    assert_eq!(r.image_setup.units, None);
    assert!(r.coordinate_operations.is_empty());
    assert_eq!(r.issues.len(), 2);
    assert_eq!(
        r.issues[0].kind,
        GerberMetadataIssueKind::UnterminatedRegion { open_line: 2 }
    );
    assert_eq!(
        r.issues[1].kind,
        GerberMetadataIssueKind::UnterminatedStepRepeat { open_line: 1 }
    );
}

/// A multiline macro is one declaration. Internal stars and X in a name are data.
#[test]
fn multiline_macro_preserves_source_and_following_lines() {
    let body = "0 ignore X1D01*\r\n$1=2*\r\n1,1,$1,0,0,0";
    let input = format!("\r\n%AMDONUTFIX*\r\n{body}*%\r\n%ADD11DONUTFIX*%D11*D03*");
    let r = parse_gerber_metadata_report(input.as_bytes());
    assert!(r.issues.is_empty(), "{:?}", r.issues);
    assert_eq!(r.aperture_macros.len(), 1);
    let m = &r.aperture_macros[0];
    assert_eq!(
        (m.line, m.name.as_str(), m.body.as_str(), m.primitive_count),
        (2, "DONUTFIX", body, 2)
    );
    assert_eq!(r.aperture_definitions[0].template, "DONUTFIX");
    assert_eq!(r.aperture_definitions[0].parameters, None);
    assert_eq!(r.aperture_definitions[0].line, 6);
    assert_eq!(r.coordinate_operations.len(), 1);
    assert_eq!(r.coordinate_operations[0].line, 6);
}

/// An unclosed extended macro cannot yield a definition or leak embedded D-codes.
#[test]
fn truncated_macro_retains_an_issue_at_its_start() {
    let r = parse_gerber_metadata_report(b"\n%AMCUT*1,1,1,0,0,0*\nX2D01*");
    assert!(r.aperture_macros.is_empty());
    assert!(r.coordinate_operations.is_empty());
    assert_eq!(r.issues.len(), 1);
    assert_eq!(r.issues[0].line, 2);
    assert!(matches!(
        &r.issues[0].kind,
        GerberMetadataIssueKind::InvalidApertureMacroValue { .. }
    ));
}

/// Invalid fields cannot be overwritten by a later valid repeat count or spacing.
#[test]
fn duplicate_repeat_fields_never_repair_invalid_values() {
    for v in ["X0X2Y1I1J0", "X2Y0Y1I1J0", "X2Y1I-1I1J0", "X2Y1I1J-1J0"] {
        let r = parse_gerber_metadata_report(format!("%SR{v}*%").as_bytes());
        assert!(r.step_repeat_events.is_empty(), "{v}");
        assert_eq!(r.issues.len(), 1);
        assert!(
            matches!(&r.issues[0].kind,GerberMetadataIssueKind::InvalidStepRepeatCommandValue{value,..} if value==v)
        );
    }
}

/// Keep positional gaps visible to both manifest readers and value diagnostics.
#[test]
fn empty_fields_never_shift_attribute_roles() {
    let r=parse_gerber_metadata_report(b"%TF.FileFunction,Copper,,L1,Top*%\n%TF.GenerationSoftware,K, ,App,1*%\n%TA.AperFunction,SMDPad,,CuDef*%");
    assert_eq!(r.metadata.file_function.as_deref(), Some("Copper,,L1,Top"));
    assert_eq!(r.metadata.generation_software.as_deref(), Some("K,,App,1"));
    assert_eq!(
        r.issues.iter().map(|i| i.line).collect::<Vec<_>>(),
        [1, 2, 3]
    );
    assert!(
        matches!(&r.issues[2].kind,GerberMetadataIssueKind::InvalidApertureAttributeValue{value,..} if value=="SMDPad,,CuDef")
    );
}

/// Prefer a declared template over a compact dimension of the same spelling.
#[test]
fn declared_macro_takes_precedence_over_compact_standard_dimensions() {
    let report = parse_gerber_metadata_report(b"%AMCX1*1,1,1,0,0,0*%%ADD10CX1*%%ADD11RX1X2*%");
    assert!(report.issues.is_empty());
    let defs = &report.aperture_definitions;
    assert_eq!(defs.len(), 2);
    assert_eq!(defs[0].template, "CX1");
    assert_eq!(defs[0].parameters, None);
    assert_eq!(defs[1].template, "R");
    assert_eq!(defs[1].parameters.as_deref(), Some("1X2"));
}

/// Fixed decimal evidence must survive values outside binary64 resolution.
#[test]
fn transform_signs_and_repeat_steps_use_the_source_digits() {
    let report=parse_gerber_metadata_report(b"%LS0.000000000000000000001*%%LR9007199254740993*%\n%SRX1Y2I0J0.000000000000000000001*%%SR*%");
    assert!(report.issues.is_empty());
    let tiny = crate::scalar::scalar("1/1000000000000000000000");
    assert_eq!(
        report.image_transforms[0].kind,
        GerberImageTransformKind::Scale(tiny.clone())
    );
    assert_eq!(
        report.image_transforms[1].kind,
        GerberImageTransformKind::Rotation(
            Scalar::from(1 << 27) * Scalar::from(1 << 26) + Scalar::one()
        )
    );
    assert!(
        matches!(&report.step_repeat_events[0].kind,GerberStepRepeatEventKind::Start{y_step,..} if *y_step==tiny)
    );
}

/// Command packing may affect source lines alone. Check the same ordered image
/// under every choice of a separator at these declaration and image boundaries.
#[test]
fn packed_and_multiline_statements_keep_the_same_modal_evidence() {
    let statements = [
        "%FSLAX46Y46*%",
        "%ADD10C,1*%",
        "D10*",
        "X1Y2D02*",
        "D03*",
        "G36*",
        "X3D01*",
        "G37*",
        "X4D01*",
        "M02*",
    ];
    let mut expected = parse_gerber_metadata_report(statements.concat().as_bytes());
    assert!(expected.issues.is_empty());
    assert_eq!(expected.coordinate_operations.len(), 4);
    assert_eq!(expected.aperture_uses.len(), 3);
    for mask in 0..(1 << 9) {
        let mut source = String::new();
        let mut lines = Vec::new();
        let mut line = 1;
        for (index, statement) in statements.iter().enumerate() {
            lines.push(line);
            source.push_str(statement);
            if mask & (1 << index) != 0 {
                source.push_str("\r\n");
                line += 1;
            }
        }
        expected.aperture_definitions[0].line = lines[1];
        for (event, index) in expected.aperture_uses.iter_mut().zip([2, 4, 8]) {
            event.line = lines[index];
        }
        for (event, index) in expected.coordinate_operations.iter_mut().zip([3, 4, 6, 8]) {
            event.line = lines[index];
        }
        for (event, index) in expected.region_events.iter_mut().zip([5, 7]) {
            event.line = lines[index];
        }
        assert_eq!(
            parse_gerber_metadata_report(source.as_bytes()),
            expected,
            "mask {mask}"
        );
    }
}

/// The first axis occurrence wins even if blank. Non-ASCII payloads are
/// evidence, and a damaged byte must not break slicing at the next field.
#[test]
fn raw_axis_boundaries_preserve_first_occurrences_and_lossy_text() {
    let report = parse_gerber_metadata_report(b"X X1Y02Y4I\xffJ-2D02*");
    assert_eq!(report.coordinate_operations.len(), 1);
    let op = &report.coordinate_operations[0];
    assert_eq!(op.x, None);
    assert_eq!(op.y.as_deref(), Some("02"));
    assert_eq!(op.i.as_deref(), Some("\u{fffd}"));
    assert_eq!(op.j.as_deref(), Some("-2"));
}
