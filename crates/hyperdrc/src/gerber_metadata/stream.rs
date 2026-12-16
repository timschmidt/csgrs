//! Source order, modal image state and coordinate evidence.

use super::declarations::{capture_aperture_macro, capture_attribute};
use super::*;
use crate::geometry::SourceUnit;

/// Visit declarations and operations in byte order. Only AM owns internal stars
/// and newlines. A line ending also terminates a bare legacy command.
pub(super) fn scan(mut text: &str, report: &mut GerberMetadataReport) {
    let mut line = 1;
    let mut current_aperture = None;
    let mut open_region_line = None;
    let mut open_step_repeat_line = None;

    while let Some(&first) = text.as_bytes().first() {
        if first == b'*' || first.is_ascii_whitespace() {
            line += usize::from(first == b'\n');
            text = &text[1..];
            continue;
        }
        if let Some(rest) = text.strip_prefix('%') {
            let (block, tail) = match rest.split_once('%') {
                Some(pair) => pair,
                None if rest.trim_start().starts_with("AM") => {
                    report.issues.push(GerberMetadataIssue {
                        line,
                        kind: GerberMetadataIssueKind::InvalidApertureMacroValue {
                            command: "AM".into(),
                            value: rest.trim_start()[2..].trim().into(),
                        },
                    });
                    break;
                }
                // Recover a declaration missing its closing delimiter at the line boundary.
                None => rest.split_at(rest.find('\n').unwrap_or(rest.len())),
            };
            let command = block.trim().trim_end_matches('*').trim();
            if command.starts_with("AM") {
                capture_aperture_macro(command, line, report);
            } else {
                capture_attribute(command, line, &mut open_step_repeat_line, report);
            }
            line += block.bytes().filter(|&b| b == b'\n').count();
            text = tail;
            continue;
        }

        let end = if text.starts_with("AM") {
            text.find('\n')
        } else {
            text.bytes().position(|b| matches!(b, b'*' | b'\n'))
        };
        let (command, tail) = text.split_at(end.unwrap_or(text.len()));
        text = tail;
        let command = command.trim();
        if command == "M02" {
            break;
        }
        if let Some(comment) = command.strip_prefix("G04 #@!") {
            let attr = comment.trim();
            if attr.starts_with("TF.")
                || attr.starts_with("TA.")
                || attr.starts_with("TO.")
                || attr.starts_with("TD")
            {
                capture_attribute(attr, line, &mut open_step_repeat_line, report);
            }
        } else if command.starts_with("AM") {
            capture_aperture_macro(command.trim_end_matches('*'), line, report);
        } else if matches!(first, b'G' | b'D' | b'X' | b'Y' | b'I' | b'J') {
            capture_image_operation(
                command,
                line,
                &mut current_aperture,
                &mut open_region_line,
                report,
            );
        } else {
            capture_attribute(command, line, &mut open_step_repeat_line, report);
        }
    }

    if let Some(open_line) = open_region_line {
        report.issues.push(GerberMetadataIssue {
            line: open_line,
            kind: GerberMetadataIssueKind::UnterminatedRegion { open_line },
        });
    }
    if let Some(open_line) = open_step_repeat_line {
        report.issues.push(GerberMetadataIssue {
            line: open_line,
            kind: GerberMetadataIssueKind::UnterminatedStepRepeat { open_line },
        });
    }
}

/// Apply explicit mode prefixes before processing the remaining region, selection or
/// operation command. Retain the first opening line on nesting. Only strokes outside regions
/// and flashes consume an aperture.
fn capture_image_operation(
    command: &str,
    line: usize,
    current_aperture: &mut Option<u32>,
    open_region_line: &mut Option<usize>,
    report: &mut GerberMetadataReport,
) {
    let mut command = command;
    while let Some((code, length)) = leading_g_code(command) {
        if !capture_image_mode_command(code, line, report) {
            break;
        }
        command = command[length..].trim_start();
    }

    match command {
        "G36" => {
            // Ucamco Gerber Layer Format Specification, rev. 2024.05, defines
            // G36/G37 as the region start/end commands for filled contours.
            // Region boundaries matter for later checks because an extracted
            // polygon can otherwise lose the source evidence that it came from
            // a region rather than repeated stroked draws.
            if let Some(open_line) = *open_region_line {
                report.issues.push(GerberMetadataIssue {
                    line,
                    kind: GerberMetadataIssueKind::NestedRegion { open_line },
                });
            } else {
                *open_region_line = Some(line);
            }
            report.region_events.push(GerberRegionEvent {
                line,
                kind: GerberRegionEventKind::Start,
            });
            return;
        }
        "G37" => {
            if open_region_line.take().is_none() {
                report.issues.push(GerberMetadataIssue {
                    line,
                    kind: GerberMetadataIssueKind::UnmatchedRegionEnd,
                });
            }
            report.region_events.push(GerberRegionEvent {
                line,
                kind: GerberRegionEventKind::End,
            });
            return;
        }
        _ => {}
    }

    let Some((fields, operation)) = trailing_operation_code(command) else {
        return;
    };
    if operation >= 10 && matches!(fields, "" | "G54") {
        let d_code = operation;
        if aperture_defined(report, d_code) {
            *current_aperture = Some(d_code);
            report.aperture_uses.push(GerberApertureUse {
                line,
                d_code,
                kind: GerberApertureUseKind::Select,
            });
        } else {
            *current_aperture = None;
            report.issues.push(GerberMetadataIssue {
                line,
                kind: GerberMetadataIssueKind::UndefinedApertureSelection { d_code },
            });
        }
        return;
    }

    capture_coordinate_operation(fields, line, operation, report);
    let kind = match operation {
        1 if open_region_line.is_none() => Some(GerberApertureUseKind::Draw),
        3 => Some(GerberApertureUseKind::Flash),
        _ => None,
    };
    let Some(kind) = kind else {
        return;
    };
    let Some(d_code) = *current_aperture else {
        report.issues.push(GerberMetadataIssue {
            line,
            kind: GerberMetadataIssueKind::MissingCurrentAperture {
                operation: format!("D{operation:02}"),
            },
        });
        return;
    };
    report
        .aperture_uses
        .push(GerberApertureUse { line, d_code, kind });
}

/// Record explicit D01–D03 fields on the grid known at this command, even if the selected
/// aperture is missing. Other D-codes have no coordinate event.
fn capture_coordinate_operation(
    command: &str,
    line: usize,
    operation: u32,
    report: &mut GerberMetadataReport,
) {
    let kind = match operation {
        1 => Some(GerberCoordinateOperationKind::Draw),
        2 => Some(GerberCoordinateOperationKind::Move),
        3 => Some(GerberCoordinateOperationKind::Flash),
        _ => None,
    };
    let Some(kind) = kind else {
        return;
    };

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, defines D01,
    // D02, and D03 as draw, move, and flash operations. Storing the raw
    // coordinate fields keeps parser diagnostics explainable after the geometry
    // loader has already converted the image stream into flattened polygons.
    let [x, y, i, j] = coordinate_fields(command);
    report
        .coordinate_operations
        .push(GerberCoordinateOperation {
            line,
            kind,
            x,
            y,
            i,
            j,
            grid: gerber_coordinate_grid(report.image_setup.coordinate_format),
        });
}

/// Derive ticks per file unit from the decimal digit count. Return unknown before any
/// accepted format or if the denominator would overflow.
fn gerber_coordinate_grid(format: Option<GerberCoordinateFormat>) -> SourceGridFacts {
    let Some(format) = format else {
        return SourceGridFacts::UNKNOWN;
    };
    10_u64
        .checked_pow(u32::from(format.decimal_digits))
        .map(|denominator| SourceGridFacts::source_grid(SourceUnit::Gerber, denominator))
        .unwrap_or(SourceGridFacts::UNKNOWN)
}

/// Append one interpolation or quadrant event and indicate whether the caller can consume the
/// G-code prefix. Repeated declarations remain separate events.
fn capture_image_mode_command(g_code: u32, line: usize, report: &mut GerberMetadataReport) -> bool {
    match g_code {
        1 => {
            // Ucamco Gerber Layer Format Specification, rev. 2024.05, defines
            // G01/G02/G03 as stateful interpolation modes. Preserving explicit
            // declarations lets parser diagnostics explain whether an extracted
            // segment originated from linear or circular image semantics.
            report.interpolation_events.push(GerberInterpolationEvent {
                line,
                mode: GerberInterpolationMode::Linear,
            });
        }
        2 => {
            report.interpolation_events.push(GerberInterpolationEvent {
                line,
                mode: GerberInterpolationMode::ClockwiseCircular,
            });
        }
        3 => {
            report.interpolation_events.push(GerberInterpolationEvent {
                line,
                mode: GerberInterpolationMode::CounterClockwiseCircular,
            });
        }
        74 => {
            // Ucamco Gerber Layer Format Specification, rev. 2024.05, defines
            // G74/G75 as arc quadrant modes. The mode influences how arc center
            // offsets are interpreted before geometry flattening.
            report.quadrant_events.push(GerberQuadrantEvent {
                line,
                mode: GerberQuadrantMode::Single,
            });
        }
        75 => {
            report.quadrant_events.push(GerberQuadrantEvent {
                line,
                mode: GerberQuadrantMode::Multi,
            });
        }
        _ => return false,
    }

    true
}

/// Parse the initial ASCII digit run after G and return the code and byte offset of the
/// following fields. Missing or overflowing numbers stop prefix handling.
fn leading_g_code(command: &str) -> Option<(u32, usize)> {
    let rest = command.strip_prefix('G')?;
    let digit_len = rest
        .bytes()
        .take_while(|byte| byte.is_ascii_digit())
        .count();
    if digit_len == 0 {
        return None;
    }
    let digits = rest.get(..digit_len)?;
    Some((digits.parse::<u32>().ok()?, 1 + digit_len))
}

/// Accept a decimal D-code on its own, after a legacy G54 selector prefix or following raw
/// axis fields. Leave field syntax to the image parser.
fn trailing_operation_code(command: &str) -> Option<(&str, u32)> {
    let (fields, digits) = command.split_once('D')?;
    if !fields.is_empty()
        && fields != "G54"
        && !matches!(fields.as_bytes()[0], b'X' | b'Y' | b'I' | b'J')
    {
        return None;
    }
    if !digits.as_bytes().first()?.is_ascii_digit() {
        return None;
    }
    Some((fields, digits.parse().ok()?))
}

/// Split raw X, Y, I and J spellings at ASCII markers in one backward pass.
/// Retaining slices until the end keeps the first occurrence even when it is
/// blank. Only the returned nonempty fields need owned storage.
fn coordinate_fields(fields: &str) -> [Option<String>; 4] {
    let mut values = [None; 4];
    let mut end = fields.len();
    for (index, byte) in fields.bytes().enumerate().rev() {
        let slot = match byte {
            b'X' => 0,
            b'Y' => 1,
            b'I' => 2,
            b'J' => 3,
            b'G' => {
                end = index;
                continue;
            }
            _ => continue,
        };
        let value = fields[index + 1..end].trim();
        values[slot] = (!value.is_empty()).then_some(value);
        end = index;
    }
    values.map(|value| value.map(str::to_owned))
}

/// Look only among accepted definitions already seen in this image stream.
fn aperture_defined(report: &GerberMetadataReport, d_code: u32) -> bool {
    report
        .aperture_definitions
        .iter()
        .any(|definition| definition.d_code == d_code)
}
