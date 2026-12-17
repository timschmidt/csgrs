//! Capture extended commands and validate their supported value forms.

use super::*;
use crate::date::parse_iso_day;
use crate::scalar::parse_source_scalar;
use std::fmt::Debug;

/// Dispatch supported declarations and attributes by command prefix. Unknown names produce no
/// evidence. Macros are handled separately to preserve embedded stars.
pub(super) fn capture_attribute(
    command: &str,
    line: usize,
    open_step_repeat_line: &mut Option<usize>,
    report: &mut GerberMetadataReport,
) {
    if command.starts_with("MO") {
        capture_unit_command(command, line, report);
    } else if command.starts_with("FS") {
        capture_format_command(command, line, report);
    } else if command.starts_with("LP") {
        capture_polarity_command(command, line, report);
    } else if command.starts_with("LM") {
        capture_mirror_command(command, line, report);
    } else if command.starts_with("LR") {
        capture_rotation_command(command, line, report);
    } else if command.starts_with("LS") {
        capture_scale_command(command, line, report);
    } else if command.starts_with("SR") {
        capture_step_repeat_command(command, line, open_step_repeat_line, report);
    } else if command.starts_with("ADD") {
        capture_aperture_definition(command, line, report);
    } else if command.starts_with("TF.") {
        capture_tf_attribute(command, line, report);
    } else if command_is_attribute(command, "TA.AperFunction") {
        capture_aper_function(command, line, report);
    } else if command.starts_with("TO.") {
        capture_object_attribute(command, line, report);
    } else if command.starts_with("TD") {
        capture_attribute_delete(command, line, report);
    }
}

/// Record a global reset or named deletion without removing earlier evidence. Diagnose
/// malformed targets.
fn capture_attribute_delete(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = command.strip_prefix("TD") else {
        return;
    };

    let target = if value.is_empty() {
        GerberAttributeDeleteTarget::All
    } else if valid_attribute_delete_target(value) {
        GerberAttributeDeleteTarget::Named(value.trim().to_string())
    } else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidAttributeDeleteValue {
                command: "TD".to_string(),
                value: value.to_string(),
            },
        });
        return;
    };

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, defines `%TD*%`
    // and `%TD.<attribute>*%` as deletion commands for active attributes.
    // HyperDRC preserves the command as source evidence without mutating
    // earlier declarations. Exact lifetime tracking would require the original
    // order across event categories.
    report
        .attribute_deletes
        .push(GerberAttributeDelete { line, target });
}

/// Keep the first accepted definition per name, comparing subsequent bodies as text and
/// reporting malformed or repeated macros at their declaration lines.
pub(super) fn capture_aperture_macro(
    command: &str,
    line: usize,
    report: &mut GerberMetadataReport,
) {
    let Some(value) = command.strip_prefix("AM") else {
        return;
    };
    if value.is_empty() {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingApertureMacroValue {
                command: "AM".to_string(),
            },
        });
        return;
    }

    let Some(macro_definition) = parse_aperture_macro_value(value, line) else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidApertureMacroValue {
                command: "AM".to_string(),
                value: value.to_string(),
            },
        });
        return;
    };

    if let Some(existing) = report
        .aperture_macros
        .iter()
        .find(|existing| existing.name == macro_definition.name)
    {
        let kind = if existing.body == macro_definition.body {
            GerberMetadataIssueKind::DuplicateApertureMacro {
                name: macro_definition.name,
            }
        } else {
            GerberMetadataIssueKind::ConflictingApertureMacro {
                name: macro_definition.name.clone(),
                first: aperture_macro_label(existing),
                duplicate: aperture_macro_label(&macro_definition),
            }
        };
        report.issues.push(GerberMetadataIssue { line, kind });
        return;
    }

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 4.5
    // defines aperture macros as reusable aperture templates. HyperDRC stores
    // the body as source evidence instead of expanding primitives here because
    // geometry expansion belongs to the Gerber image parser, while package
    // readiness needs to know that custom macro apertures were present.
    report.aperture_macros.push(macro_definition);
}

/// Record valid repeat transitions without expanding geometry. Diagnose stray ends and nested
/// starts while retaining the first open line for recovery.
fn capture_step_repeat_command(
    command: &str,
    line: usize,
    open_step_repeat_line: &mut Option<usize>,
    report: &mut GerberMetadataReport,
) {
    let Some(value) = command.strip_prefix("SR") else {
        return;
    };

    if value.is_empty() {
        if open_step_repeat_line.take().is_none() {
            report.issues.push(GerberMetadataIssue {
                line,
                kind: GerberMetadataIssueKind::UnmatchedStepRepeatEnd,
            });
        }
        report.step_repeat_events.push(GerberStepRepeatEvent {
            line,
            kind: GerberStepRepeatEventKind::End,
        });
        return;
    }

    let Some((x_repeats, y_repeats, x_step, y_step)) = parse_step_repeat_value(value) else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidStepRepeatCommandValue {
                command: "SR".to_string(),
                value: value.to_string(),
            },
        });
        return;
    };

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, defines
    // `%SRX<n>Y<n>I<n>J<n>*%` as a stateful step-and-repeat block. Preserving
    // the transition is important because downstream polygon evidence has
    // already lost whether repeated copper came from explicit objects or a
    // compact repeat command in the manufacturing image.
    if let Some(open_line) = *open_step_repeat_line {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::NestedStepRepeat { open_line },
        });
    } else {
        *open_step_repeat_line = Some(line);
    }
    report.step_repeat_events.push(GerberStepRepeatEvent {
        line,
        kind: GerberStepRepeatEventKind::Start {
            x_repeats,
            y_repeats,
            x_step,
            y_step,
        },
    });
}

/// Recognize millimeters or inches, retaining the first accepted mode and reporting missing,
/// invalid or repeated declarations.
fn capture_unit_command(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = command.strip_prefix("MO") else {
        return;
    };
    if value.is_empty() {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingImageCommandValue {
                command: "MO".to_string(),
            },
        });
        return;
    }

    let units = match value {
        "MM" => Some(GerberUnits::Millimeters),
        "IN" => Some(GerberUnits::Inches),
        _ => None,
    };
    let Some(units) = units else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidImageCommandValue {
                command: "MO".to_string(),
                value: value.to_string(),
            },
        });
        return;
    };
    insert_image_command(
        &mut report.image_setup.units,
        "MO",
        units,
        value.to_string(),
        line,
        &mut report.issues,
    );
}

/// Install the first supported fixed coordinate format. Unsupported formats generate
/// diagnostics without changing the grid.
fn capture_format_command(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = command.strip_prefix("FS") else {
        return;
    };
    if value.is_empty() {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingImageCommandValue {
                command: "FS".to_string(),
            },
        });
        return;
    }

    let Some(format) = parse_coordinate_format(value) else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidImageCommandValue {
                command: "FS".to_string(),
                value: value.to_string(),
            },
        });
        return;
    };
    insert_image_command(
        &mut report.image_setup.coordinate_format,
        "FS",
        format,
        value.to_string(),
        line,
        &mut report.issues,
    );
}

/// Append each dark or clear change and distinguish a missing mode from an unknown one.
fn capture_polarity_command(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = command.strip_prefix("LP") else {
        return;
    };
    if value.is_empty() {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingPolarityCommandValue {
                command: "LP".to_string(),
            },
        });
        return;
    }

    let polarity = match value {
        "D" => Some(GerberImagePolarity::Dark),
        "C" => Some(GerberImagePolarity::Clear),
        _ => None,
    };
    let Some(polarity) = polarity else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidPolarityCommandValue {
                command: "LP".to_string(),
                value: value.to_string(),
            },
        });
        return;
    };

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, defines image
    // polarity as a stateful dark/clear command. Preserving every transition is
    // useful because flattened geometry no longer shows whether a region came
    // from additive copper or subtractive clear polarity.
    report
        .polarity_changes
        .push(GerberPolarityChange { line, polarity });
}

/// Preserve explicit reflection and reset modes. Invalid operands generate an issue without a
/// transform event.
fn capture_mirror_command(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = command.strip_prefix("LM") else {
        return;
    };
    if value.is_empty() {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingImageCommandValue {
                command: "LM".to_string(),
            },
        });
        return;
    }

    let mode = match value {
        "N" => Some(GerberMirrorMode::None),
        "X" => Some(GerberMirrorMode::X),
        "Y" => Some(GerberMirrorMode::Y),
        "XY" => Some(GerberMirrorMode::XY),
        _ => None,
    };
    let Some(mode) = mode else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidImageCommandValue {
                command: "LM".to_string(),
                value: value.to_string(),
            },
        });
        return;
    };

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, defines `%LM`,
    // `%LR`, and `%LS` as stateful image transformation commands. HyperDRC
    // preserves them as source evidence because downstream flattened geometry
    // generally cannot explain that an object was produced under mirror,
    // rotation, or scale state.
    report.image_transforms.push(GerberImageTransform {
        line,
        kind: GerberImageTransformKind::Mirror(mode),
    });
}

/// Store parsed signed degrees without rounding or modular reduction. Diagnose absent or
/// unparseable angles.
fn capture_rotation_command(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = command.strip_prefix("LR") else {
        return;
    };
    let Some(rotation) = parse_source_scalar(value) else {
        let kind = if value.is_empty() {
            GerberMetadataIssueKind::MissingImageCommandValue {
                command: "LR".to_string(),
            }
        } else {
            GerberMetadataIssueKind::InvalidImageCommandValue {
                command: "LR".to_string(),
                value: value.to_string(),
            }
        };
        report.issues.push(GerberMetadataIssue { line, kind });
        return;
    };

    report.image_transforms.push(GerberImageTransform {
        line,
        kind: GerberImageTransformKind::Rotation(rotation),
    });
}

/// Require a parsed and provably positive scale. Missing or rejected operands yield an issue
/// instead of an identity transform.
fn capture_scale_command(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = command.strip_prefix("LS") else {
        return;
    };
    let Some(scale) =
        parse_source_scalar(value).filter(|scale| crate::scalar::gt(scale, &Scalar::zero()))
    else {
        let kind = if value.is_empty() {
            GerberMetadataIssueKind::MissingImageCommandValue {
                command: "LS".to_string(),
            }
        } else {
            GerberMetadataIssueKind::InvalidImageCommandValue {
                command: "LS".to_string(),
                value: value.to_string(),
            }
        };
        report.issues.push(GerberMetadataIssue { line, kind });
        return;
    };

    report.image_transforms.push(GerberImageTransform {
        line,
        kind: GerberImageTransformKind::Scale(scale),
    });
}

/// Keep the first accepted definition per D-code. Compare subsequent template and parameter
/// text to distinguish repeats from conflicts.
fn capture_aperture_definition(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = command.strip_prefix("ADD") else {
        return;
    };
    if value.is_empty() {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingApertureDefinitionValue {
                command: "ADD".to_string(),
            },
        });
        return;
    }

    let Some(definition) = parse_aperture_definition_value(value, line, &report.aperture_macros)
    else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidApertureDefinitionValue {
                command: "ADD".to_string(),
                value: value.to_string(),
            },
        });
        return;
    };

    if let Some(existing) = report
        .aperture_definitions
        .iter()
        .find(|existing| existing.d_code == definition.d_code)
    {
        let kind = if same_aperture_definition(existing, &definition) {
            GerberMetadataIssueKind::DuplicateApertureDefinition {
                d_code: definition.d_code,
            }
        } else {
            GerberMetadataIssueKind::ConflictingApertureDefinition {
                d_code: definition.d_code,
                first: aperture_definition_label(existing),
                duplicate: aperture_definition_label(&definition),
            }
        };
        report.issues.push(GerberMetadataIssue { line, kind });
        return;
    }

    report.aperture_definitions.push(definition);
}

/// Route recognized file attributes to mandatory value checks except for the optional
/// shared-coordinate identifier.
fn capture_tf_attribute(command: &str, line: usize, report: &mut GerberMetadataReport) {
    if command_is_attribute(command, "TF.Part") {
        capture_required_attribute(command, "TF.Part", line, report);
    } else if command_is_attribute(command, "TF.FileFunction") {
        capture_required_attribute(command, "TF.FileFunction", line, report);
    } else if command_is_attribute(command, "TF.FilePolarity") {
        capture_required_attribute(command, "TF.FilePolarity", line, report);
    } else if command_is_attribute(command, "TF.CreationDate") {
        capture_required_attribute(command, "TF.CreationDate", line, report);
    } else if command_is_attribute(command, "TF.GenerationSoftware") {
        capture_required_attribute(command, "TF.GenerationSoftware", line, report);
    } else if command_is_attribute(command, "TF.ProjectId") {
        capture_required_attribute(command, "TF.ProjectId", line, report);
    } else if command_is_attribute(command, "TF.MD5") {
        capture_required_attribute(command, "TF.MD5", line, report);
    } else if command_is_attribute(command, "TF.SameCoordinates")
        && let Some(value) = optional_attribute_value(command, "TF.SameCoordinates")
    {
        insert_attribute(
            &mut report.metadata.same_coordinates,
            "TF.SameCoordinates",
            value,
            line,
            &mut report.issues,
        );
    }
}

/// Preserve nonempty aperture intent even if its qualifiers trigger a diagnostic.
fn capture_aper_function(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(value) = attribute_value(command, "TA.AperFunction") else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingApertureAttributeValue {
                attribute: "TA.AperFunction".to_string(),
            },
        });
        return;
    };

    if !valid_aper_function_value(&value) {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidApertureAttributeValue {
                attribute: "TA.AperFunction".to_string(),
                value: value.clone(),
            },
        });
    }
    report.aperture_functions.push(GerberApertureMetadata {
        line,
        function: value,
    });
}

/// Project net, component and pin declarations without matching longer X3 names by prefix.
fn capture_object_attribute(command: &str, line: usize, report: &mut GerberMetadataReport) {
    if command_is_attribute(command, "TO.N") {
        capture_net_attribute(command, line, report);
    } else if command_is_attribute(command, "TO.C") {
        capture_component_attribute(command, line, report);
    } else if command_is_attribute(command, "TO.P") {
        capture_pin_attribute(command, line, report);
    }
}

/// Require a complete name followed by a comma or the end of the command.
fn command_is_attribute(command: &str, attribute: &str) -> bool {
    command == attribute
        || command
            .strip_prefix(attribute)
            .is_some_and(|suffix| suffix.starts_with(','))
}

/// Retain ordered net fields, including the single empty marker. Diagnose invalid lists while
/// preserving them for review.
fn capture_net_attribute(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(nets) = raw_attribute_fields(command, "TO.N") else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingObjectAttributeValue {
                attribute: "TO.N".to_string(),
            },
        });
        return;
    };

    if !valid_net_attribute_fields(&nets) {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidObjectAttributeValue {
                attribute: "TO.N".to_string(),
                value: nets.join(","),
            },
        });
    }
    report
        .object_attributes
        .push(GerberObjectMetadata::Net { line, nets });
}

/// Record exactly one nonempty reference designator. Distinguish a missing field list from
/// invalid content.
fn capture_component_attribute(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(fields) = raw_attribute_fields(command, "TO.C") else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingObjectAttributeValue {
                attribute: "TO.C".to_string(),
            },
        });
        return;
    };

    let refdes = fields.first().map_or("", String::as_str);
    if fields.len() != 1 || refdes.is_empty() {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidObjectAttributeValue {
                attribute: "TO.C".to_string(),
                value: fields.join(","),
            },
        });
        return;
    }
    report
        .object_attributes
        .push(GerberObjectMetadata::Component {
            line,
            refdes: refdes.to_string(),
        });
}

/// Require a reference and one pin field. An empty pin means no number, and forms outside
/// this two-field projection yield an issue.
fn capture_pin_attribute(command: &str, line: usize, report: &mut GerberMetadataReport) {
    let Some(fields) = raw_attribute_fields(command, "TO.P") else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingObjectAttributeValue {
                attribute: "TO.P".to_string(),
            },
        });
        return;
    };

    let refdes = fields.first().map_or("", String::as_str);
    if fields.len() != 2 || refdes.is_empty() {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::InvalidObjectAttributeValue {
                attribute: "TO.P".to_string(),
                value: fields.join(","),
            },
        });
        return;
    }

    let pin = &fields[1];
    report.object_attributes.push(GerberObjectMetadata::Pin {
        line,
        refdes: refdes.to_string(),
        pin: (!pin.is_empty()).then(|| pin.to_string()),
    });
}

/// Report absent values before validation. Keep the first supplied file value even when it is
/// nonstandard.
fn capture_required_attribute(
    command: &str,
    attribute: &str,
    line: usize,
    report: &mut GerberMetadataReport,
) {
    let Some(value) = attribute_value(command, attribute) else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingFileAttributeValue {
                attribute: attribute.to_string(),
            },
        });
        return;
    };
    validate_standard_attribute_value(attribute, &value, line, &mut report.issues);
    let slot = match attribute {
        "TF.Part" => &mut report.metadata.part,
        "TF.FileFunction" => &mut report.metadata.file_function,
        "TF.FilePolarity" => &mut report.metadata.file_polarity,
        "TF.CreationDate" => &mut report.metadata.creation_date,
        "TF.GenerationSoftware" => &mut report.metadata.generation_software,
        "TF.ProjectId" => &mut report.metadata.project_id,
        "TF.MD5" => &mut report.metadata.md5,
        _ => return,
    };
    insert_attribute(slot, attribute, value, line, &mut report.issues);
}

/// Apply attribute-specific syntax checks and append a warning without changing the supplied
/// spelling.
fn validate_standard_attribute_value(
    attribute: &str,
    value: &str,
    line: usize,
    issues: &mut Vec<GerberMetadataIssue>,
) {
    let valid = match attribute {
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
        // 5.6.2 defines the standard `.Part` values. `Other` must carry the
        // mandatory informal field so CAM review can understand the intent.
        "TF.Part" => valid_part_value(value),
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
        // 5.6.3 defines `.FileFunction` as the layer-role attribute. HyperDRC
        // validates the role forms it consumes for package completeness:
        // Copper requires layer/side fields, while side-specific companion
        // layers such as Soldermask, Paste, and Legend require a Top/Bot side.
        // Less common functions are preserved without parser-level rejection
        // so future manifest checks can review them explicitly.
        "TF.FileFunction" => valid_file_function_value(value),
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
        // 5.6.4 restricts `.FilePolarity` to Positive or Negative.
        "TF.FilePolarity" => valid_file_polarity_value(value),
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
        // 5.6.6 defines `.CreationDate` as the file creation date and time.
        // We validate the ISO day prefix used by the manifest freshness checks
        // without attempting to interpret timezone offsets.
        "TF.CreationDate" => valid_creation_date_value(value),
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
        // 5.6.7 gives `.GenerationSoftware` the exact
        // <vendor>,<application>,<version> syntax, which is the minimum needed
        // for release-package provenance review.
        "TF.GenerationSoftware" => valid_generation_software_value(value),
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
        // 5.6.8 gives `.ProjectId` the <Name>,<GUID>,<Revision> syntax and
        // requires an RFC4122 version 1 or 4 GUID. We validate the canonical
        // hyphenated UUID form because that is what the standard examples use.
        "TF.ProjectId" => valid_project_id_value(value),
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
        // 5.6.9 defines `.MD5` as a file signature/checksum. HyperDRC validates
        // the standard 128-bit hexadecimal digest syntax here; it deliberately
        // does not recompute the checksum because a new digest dependency would
        // be a separate integration decision.
        "TF.MD5" => valid_md5_value(value),
        _ => true,
    };
    if valid {
        return;
    }

    issues.push(GerberMetadataIssue {
        line,
        kind: GerberMetadataIssueKind::InvalidFileAttributeValue {
            attribute: attribute.to_string(),
            value: value.to_string(),
        },
    });
}

/// Accept leading-zero omission and absolute coordinates with matching X/Y formats, one to
/// six integer digits and six fractional digits.
fn parse_coordinate_format(value: &str) -> Option<GerberCoordinateFormat> {
    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 4.2.2
    // defines the current coordinate format as FSLAX<n>6Y<n>6 with identical
    // X/Y digit pairs. Earlier decimal counts existed historically, but the
    // current parser diagnostic reports them as non-standard setup metadata so
    // release packages do not silently mix coordinate resolution conventions.
    let rest = value.strip_prefix("LAX")?;
    let (x_digits, y_digits) = rest.split_once('Y')?;
    if x_digits.len() != 2 || y_digits.len() != 2 || x_digits != y_digits {
        return None;
    }
    let mut digits = x_digits.bytes();
    let integer_digits = digits.next()?.checked_sub(b'0')?;
    let decimal_digits = digits.next()?.checked_sub(b'0')?;
    if !(1..=6).contains(&integer_digits) || decimal_digits != 6 {
        return None;
    }
    Some(GerberCoordinateFormat {
        integer_digits,
        decimal_digits,
    })
}

/// Require each of X, Y, I and J exactly once in any order. A rejected count or distance
/// fails the block immediately.
fn parse_step_repeat_value(value: &str) -> Option<(u32, u32, Scalar, Scalar)> {
    let fields = parse_letter_value_fields(value)?;
    let mut x_repeats = None;
    let mut y_repeats = None;
    let mut x_step = None;
    let mut y_step = None;

    for (letter, raw_value) in fields {
        match letter {
            'X' if x_repeats.is_none() => {
                x_repeats = Some(parse_positive_u32(raw_value)?);
            }
            'Y' if y_repeats.is_none() => {
                y_repeats = Some(parse_positive_u32(raw_value)?);
            }
            'I' if x_step.is_none() => {
                x_step = Some(parse_non_negative_scalar(raw_value)?);
            }
            'J' if y_step.is_none() => {
                y_step = Some(parse_non_negative_scalar(raw_value)?);
            }
            _ => return None,
        }
    }

    Some((x_repeats?, y_repeats?, x_step?, y_step?))
}

/// Split at repeat field letters and reject leading data or any empty field. Return borrowed
/// numeric spellings for independent checks.
fn parse_letter_value_fields(value: &str) -> Option<Vec<(char, &str)>> {
    if value.is_empty() {
        return None;
    }
    let mut fields = Vec::new();
    let mut current_letter = None;
    let mut current_start = 0;

    for (index, ch) in value.char_indices() {
        if matches!(ch, 'X' | 'Y' | 'I' | 'J') {
            if let Some(letter) = current_letter {
                let raw_value = value.get(current_start..index)?;
                if raw_value.is_empty() {
                    return None;
                }
                fields.push((letter, raw_value));
            } else if index != 0 {
                return None;
            }
            current_letter = Some(ch);
            current_start = index + ch.len_utf8();
        }
    }

    let letter = current_letter?;
    let raw_value = value.get(current_start..)?;
    if raw_value.is_empty() {
        return None;
    }
    fields.push((letter, raw_value));
    Some(fields)
}

/// Accept a nonzero ASCII decimal count that fits in 32 bits.
fn parse_positive_u32(value: &str) -> Option<u32> {
    (!value.is_empty() && value.bytes().all(|byte| byte.is_ascii_digit()))
        .then(|| value.parse::<u32>().ok())
        .flatten()
        .filter(|value| *value > 0)
}

/// Keep a parsed repeat distance only when its nonnegativity is proved.
fn parse_non_negative_scalar(value: &str) -> Option<Scalar> {
    parse_source_scalar(value).filter(|value| crate::scalar::ge(value, &Scalar::zero()))
}

/// Separate a decimal code of at least ten from a template and optional arguments. A declared
/// macro takes precedence over compact standard dimensions.
fn parse_aperture_definition_value(
    value: &str,
    line: usize,
    macros: &[GerberApertureMacro],
) -> Option<GerberApertureDefinition> {
    let digit_count = value.bytes().take_while(u8::is_ascii_digit).count();
    let (digits, rest) = value.split_at(digit_count);
    let d_code = digits.parse::<u32>().ok().filter(|&code| code >= 10)?;
    // Preserve the historic compact standard form (e.g. RX1X2). An X
    // elsewhere in a macro name such as DONUTFIX belongs to the name.
    let (template, parameters) = if let Some((name, args)) = rest.split_once(',') {
        (name, Some(args))
    } else if let Some((name, args)) = rest.split_once('X')
        && matches!(name, "C" | "R" | "O" | "P")
        && !macros.iter().any(|m| m.name == rest.trim())
        && args.starts_with(|ch: char| ch.is_ascii_digit() || matches!(ch, '+' | '-' | '.'))
    {
        (name, Some(args))
    } else {
        (rest, None)
    };
    let template = template.trim();
    if !valid_aperture_template(template) {
        return None;
    }
    let parameters = parameters
        .map(str::trim)
        .filter(|tail| !tail.is_empty())
        .map(str::to_string);

    if !valid_aperture_parameters(template, parameters.as_deref()) {
        return None;
    }

    Some(GerberApertureDefinition {
        line,
        d_code,
        template: template.to_string(),
        parameters,
    })
}

/// Keep a named body with at least one counted statement. Recognize primitive codes and
/// dollar-prefixed assignments without checking expressions or expanding geometry.
fn parse_aperture_macro_value(value: &str, line: usize) -> Option<GerberApertureMacro> {
    let (name, body) = value.split_once('*')?;
    let name = name.trim();
    let body = body.trim().trim_end_matches('*').trim();
    if !valid_aperture_template(name) || body.is_empty() {
        return None;
    }
    let mut primitive_count = 0;
    for statement in body.split('*').map(str::trim) {
        if statement.is_empty() || statement.starts_with("0 ") || statement.starts_with("0,") {
            continue;
        }
        if !statement.starts_with('$') {
            let (code, _) = statement.split_once(',')?;
            if !valid_macro_primitive_code(code.trim()) {
                return None;
            }
        }
        primitive_count += 1;
    }
    if primitive_count == 0 {
        return None;
    }

    Some(GerberApertureMacro {
        line,
        name: name.to_string(),
        body: body.to_string(),
        primitive_count,
    })
}

/// Recognize the supported non-comment macro codes, including legacy primitive forms.
fn valid_macro_primitive_code(code: &str) -> bool {
    matches!(code, "1" | "4" | "5" | "6" | "7" | "20" | "21" | "22")
}

/// Admit nonempty ASCII template names composed of letters, digits, dots and underscores.
fn valid_aperture_template(template: &str) -> bool {
    !template.is_empty()
        && template
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'.')
}

/// Check standard template arity, nonnegative dimensions and positive optional holes. A
/// polygon needs an integral vertex count of at least three. Custom arguments are opaque.
fn valid_aperture_parameters(template: &str, parameters: Option<&str>) -> bool {
    match template {
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 4.4
        // defines the standard C/R/O/P aperture templates and their parameter
        // counts. Macro templates are preserved without semantic validation
        // because their body can appear elsewhere in the same image stream.
        "C" => {
            let Some(values) = parse_aperture_numeric_parameters(parameters) else {
                return false;
            };
            (values.len() == 1 || values.len() == 2)
                && crate::scalar::ge(&values[0], &Scalar::zero())
                && optional_positive(values.get(1))
        }
        "R" | "O" => {
            let Some(values) = parse_aperture_numeric_parameters(parameters) else {
                return false;
            };
            (values.len() == 2 || values.len() == 3)
                && crate::scalar::ge(&values[0], &Scalar::zero())
                && crate::scalar::ge(&values[1], &Scalar::zero())
                && optional_positive(values.get(2))
        }
        "P" => {
            let Some(values) = parse_aperture_numeric_parameters(parameters) else {
                return false;
            };
            (values.len() == 2 || values.len() == 3 || values.len() == 4)
                && crate::scalar::ge(&values[0], &Scalar::zero())
                && crate::scalar::ge(&values[1], &Scalar::from(3))
                && values[1]
                    .fract_certified()
                    .is_ok_and(|fraction| fraction.definitely_zero())
                && optional_positive(values.get(3))
        }
        _ => true,
    }
}

/// Parse every X-separated dimension through the exact source scalar reader. Missing, empty
/// or rejected fields fail the entire list.
fn parse_aperture_numeric_parameters(parameters: Option<&str>) -> Option<Vec<Scalar>> {
    parameters?
        .split('X')
        .map(str::trim)
        .map(|field| {
            if field.is_empty() {
                return None;
            }
            parse_source_scalar(field)
        })
        .collect()
}

/// Allow an absent hole diameter or one proved strictly positive.
fn optional_positive(value: Option<&Scalar>) -> bool {
    value.is_none_or(|value| crate::scalar::gt(value, &Scalar::zero()))
}

/// Compare retained template and parameter strings for one code, ignoring line numbers and
/// preserving distinct numeric spellings.
fn same_aperture_definition(
    first: &GerberApertureDefinition,
    second: &GerberApertureDefinition,
) -> bool {
    first.template == second.template && first.parameters == second.parameters
}

/// Format the retained template and any arguments for a D-code conflict message.
fn aperture_definition_label(definition: &GerberApertureDefinition) -> String {
    match &definition.parameters {
        Some(parameters) => format!("{},{}", definition.template, parameters),
        None => definition.template.clone(),
    }
}

/// Include statement count and body so macro conflicts can be reviewed without expansion.
fn aperture_macro_label(macro_definition: &GerberApertureMacro) -> String {
    format!(
        "{} primitive(s): {}",
        macro_definition.primitive_count, macro_definition.body
    )
}

/// Accept either standard file polarity under ASCII case folding.
fn valid_file_polarity_value(value: &str) -> bool {
    matches!(
        value.trim().to_ascii_lowercase().as_str(),
        "positive" | "negative"
    )
}

/// Check mandatory pad and drill qualifiers for common functions. Preserve unfamiliar
/// functions with populated fields for later review.
fn valid_aper_function_value(value: &str) -> bool {
    let fields = non_empty_fields(value);
    let Some(function) = fields.first().map(|field| normalized_token(field)) else {
        return false;
    };

    match function.as_str() {
        // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
        // 5.6.10 lists `.AperFunction` values. HyperDRC validates the common
        // copper-pad, drill, and material forms whose mandatory qualifiers are
        // easy to check without layer context, while preserving less common
        // future values as parser evidence.
        "smdpad" | "bgapad" => {
            fields.len() == 2 && matches!(normalized_token(fields[1]).as_str(), "cudef" | "smdef")
        }
        "otherdrill" | "other" => fields.len() > 1,
        "viadrill" => {
            fields.len() <= 2
                && fields
                    .get(1)
                    .is_none_or(|field| valid_via_protection_code(field))
        }
        "componentdrill" => {
            fields.len() <= 2
                && fields
                    .get(1)
                    .is_none_or(|field| normalized_token(field) == "pressfit")
        }
        _ => true,
    }
}

/// Recognize the supported via protection designations after token normalization.
fn valid_via_protection_code(value: &str) -> bool {
    matches!(
        normalized_token(value).as_str(),
        "ia" | "ib" | "iia" | "iib" | "iiia" | "iiib" | "iva" | "ivb" | "v" | "vi" | "vii" | "none"
    )
}

/// Accept a single name or unconnected marker, or multiple populated names.
fn valid_net_attribute_fields(nets: &[String]) -> bool {
    if nets.is_empty() {
        return false;
    }
    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section
    // 5.6.13 defines `.N` as one or more CAD net names. The empty net name is
    // reserved for unconnected objects and `N/C` is reserved for single-pad
    // not-connected nets, so an empty field is valid only by itself.
    nets.len() == 1 || nets.iter().all(|net| !net.trim().is_empty())
}

/// Require a leading dot and at least one further ASCII name character. Permit dots,
/// underscores and hyphens.
fn valid_attribute_delete_target(value: &str) -> bool {
    let value = value.trim();
    value.starts_with('.')
        && value.len() > 1
        && value
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || matches!(byte, b'.' | b'_' | b'-'))
}

/// Select the function and its side candidate for package review and
/// automatic layer selection. Copper uses field three when present, leaving
/// the layer number as a legacy hint for two-field input. Companion roles
/// use field two. Reject gaps before selection so qualifiers cannot fill
/// missing slots. Each consumer handles its own aliases and spelling rules.
pub(crate) fn file_function_role_fields(value: &str) -> Option<(&str, Option<&str>)> {
    let fields = non_empty_fields(value);
    let function = *fields.first()?;
    let side = if fields.len() >= 3 && normalized_token(function) == "copper" {
        Some(fields[2])
    } else {
        fields.get(1).copied()
    };
    Some((function, side))
}

/// Check copper layer and side positions and the side of common companion layers. Leave
/// populated profile qualifiers and unfamiliar roles uninterpreted.
fn valid_file_function_value(value: &str) -> bool {
    let fields = non_empty_fields(value);
    let Some(function) = fields.first().map(|field| normalized_token(field)) else {
        return false;
    };

    match function.as_str() {
        "copper" => {
            fields.len() >= 3
                && valid_file_function_layer(fields[1])
                && valid_file_function_side(fields[2], true)
        }
        "soldermask" | "paste" | "legend" => {
            fields.len() == 2 && valid_file_function_side(fields[1], false)
        }
        // Profile layers are enough to identify the board outline for manifest
        // readiness. Some exporters add plating/rout qualifiers, so only the
        // primary function token is enforced here.
        "profile" => true,
        _ => true,
    }
}

/// Require L or l and one or more decimal digits without assuming a board layer count.
fn valid_file_function_layer(value: &str) -> bool {
    let value = value.trim();
    let Some(layer_number) = value.strip_prefix('L').or_else(|| value.strip_prefix('l')) else {
        return false;
    };
    !layer_number.is_empty() && layer_number.bytes().all(|byte| byte.is_ascii_digit())
}

/// Accept Top and Bot after normalization and optionally Inr for copper.
fn valid_file_function_side(value: &str, allow_inner: bool) -> bool {
    match normalized_token(value).as_str() {
        "top" | "bot" => true,
        "inr" => allow_inner,
        _ => false,
    }
}

/// Recognize common part categories and require a description for Other.
fn valid_part_value(value: &str) -> bool {
    let fields = non_empty_fields(value);
    let Some(kind) = fields.first() else {
        return false;
    };
    match kind.to_ascii_lowercase().as_str() {
        "single" | "array" | "fabricationpanel" | "coupon" => true,
        "other" => fields.len() > 1,
        _ => false,
    }
}

/// Fold ASCII case and remove embedded ASCII spacing, hyphens and underscores for role
/// comparisons only.
pub(crate) fn normalized_token(value: &str) -> String {
    value
        .trim()
        .chars()
        .filter(|ch| !ch.is_ascii_whitespace() && *ch != '-' && *ch != '_')
        .collect::<String>()
        .to_ascii_lowercase()
}

/// Check the calendar day and require end of input or T after it. The time and zone suffix
/// are unchecked.
pub(crate) fn valid_creation_date_value(value: &str) -> bool {
    let value = value.trim();
    let Some(date) = value.get(0..10) else {
        return false;
    };
    parse_iso_day(date).is_some() && (value.len() == 10 || value.as_bytes().get(10) == Some(&b'T'))
}

/// Require three populated fields for vendor, application and version.
fn valid_generation_software_value(value: &str) -> bool {
    non_empty_fields(value).len() == 3
}

/// Require a populated name, accepted GUID and revision in their original positions.
fn valid_project_id_value(value: &str) -> bool {
    let fields = non_empty_fields(value);
    fields.len() == 3 && valid_rfc4122_v1_or_v4_guid(fields[1])
}

/// Return trimmed fields only if all positions are populated. An empty result signals failure
/// so qualifiers can never move into a missing position.
fn non_empty_fields(value: &str) -> Vec<&str> {
    let fields: Vec<_> = value.split(',').map(str::trim).collect();
    if fields.contains(&"") {
        Vec::new()
    } else {
        fields
    }
}

/// Check hexadecimal grouping, version 1 or 4 and the RFC variant bits without inferring
/// project identity.
fn valid_rfc4122_v1_or_v4_guid(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.len() != 36
        || bytes[8] != b'-'
        || bytes[13] != b'-'
        || bytes[18] != b'-'
        || bytes[23] != b'-'
    {
        return false;
    }
    if !bytes
        .iter()
        .enumerate()
        .filter(|(index, _)| !matches!(index, 8 | 13 | 18 | 23))
        .all(|(_, byte)| byte.is_ascii_hexdigit())
    {
        return false;
    }

    matches!(bytes[14], b'1' | b'4')
        && matches!(bytes[19].to_ascii_lowercase(), b'8' | b'9' | b'a' | b'b')
}

/// Check only the length and hexadecimal spelling of a claimed digest. File bytes are never
/// hashed here.
fn valid_md5_value(value: &str) -> bool {
    let value = value.trim();
    value.len() == 32 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

/// Fill a vacant file slot and classify later values by exact string equality with its first
/// entry.
fn insert_attribute(
    slot: &mut Option<String>,
    attribute: &str,
    value: String,
    line: usize,
    issues: &mut Vec<GerberMetadataIssue>,
) {
    let Some(first) = slot.as_ref() else {
        *slot = Some(value);
        return;
    };

    let kind = if first == &value {
        GerberMetadataIssueKind::DuplicateFileAttribute {
            attribute: attribute.to_string(),
            value,
        }
    } else {
        GerberMetadataIssueKind::ConflictingFileAttribute {
            attribute: attribute.to_string(),
            first: first.clone(),
            duplicate: value,
        }
    };
    issues.push(GerberMetadataIssue { line, kind });
}

/// Keep the first accepted typed setting, formatting equal repeats and conflicting
/// replacements for diagnostics.
fn insert_image_command<T: Copy + Debug + Eq>(
    slot: &mut Option<T>,
    command: &str,
    value: T,
    raw_value: String,
    line: usize,
    issues: &mut Vec<GerberMetadataIssue>,
) {
    let Some(first) = slot.as_ref() else {
        *slot = Some(value);
        return;
    };

    let kind = if first == &value {
        GerberMetadataIssueKind::DuplicateImageCommand {
            command: command.to_string(),
            value: raw_value,
        }
    } else {
        GerberMetadataIssueKind::ConflictingImageCommand {
            command: command.to_string(),
            first: format!("{first:?}"),
            duplicate: raw_value,
        }
    };
    issues.push(GerberMetadataIssue { line, kind });
}

/// Require at least one populated field and retain all separators, including those next to
/// empty fields.
fn attribute_value(command: &str, name: &str) -> Option<String> {
    optional_attribute_value(command, name).filter(|v| v.bytes().any(|b| b != b','))
}

/// Preserve a bare marker as an empty string and trim comma-separated fields without shifting
/// positions.
fn optional_attribute_value(command: &str, name: &str) -> Option<String> {
    let rest = command.strip_prefix(name)?;
    if rest.is_empty() {
        return Some(String::new());
    }
    Some(
        rest.strip_prefix(',')?
            .split(',')
            .map(str::trim)
            .collect::<Vec<_>>()
            .join(","),
    )
}

/// Require a comma and retain every trimmed object field, including explicit empty net and
/// pin markers.
fn raw_attribute_fields(command: &str, name: &str) -> Option<Vec<String>> {
    let rest = command.strip_prefix(name)?;
    let rest = rest.strip_prefix(',')?;
    Some(
        rest.split(',')
            .map(|field| field.trim().to_string())
            .collect(),
    )
}
