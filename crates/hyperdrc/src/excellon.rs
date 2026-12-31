//! Excellon drill parser with non-fatal parser diagnostics.
//!
//! The parser accepts common Excellon unit declarations, tool definitions, and
//! hit records, returning drill geometry plus issues that can be surfaced as
//! readiness findings without aborting the rest of a package run.
//!
//! Reliability note: Excellon coordinate formats and headers vary by CAM
//! exporter. Unit inference or malformed-tool recovery is suspect and should be
//! checked against the fabrication drill report before release.

use std::collections::HashMap;
use std::path::Path;

use anyhow::{Context, Result};

use crate::Scalar;
use crate::geometry::{SourceGridFacts, SourceScalar, SourceUnit};
use crate::kicad::DrillFeature;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Source units applied to newly read coordinates and diameter definitions.
pub enum ExcellonUnits {
    /// One source unit equals one millimeter.
    Metric,
    /// One source unit equals exactly 25.4 millimeters.
    Inch,
}

/// Positive integer and fractional widths of an unsigned coordinate magnitude.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ExcellonCoordinateFormat {
    /// Digits before the implied decimal point.
    pub integer_digits: u8,
    /// Digits after the implied decimal point.
    pub decimal_digits: u8,
}

/// Plating intent inferred from common Excellon drill-file names.
///
/// CAM exporters commonly split plated through-hole and non-plated through-hole
/// drills into sidecars named with `PTH` and `NPTH`. Excellon itself is the CNC
/// transfer format, so this filename-derived intent is release-package evidence
/// rather than a replacement for the fabrication drawing.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExcellonPlatingIntent {
    /// Filename evidence indicates plated through-hole drill data.
    Plated,
    /// Filename evidence indicates non-plated through-hole drill data.
    NonPlated,
}

/// Excellon program-structure evidence recovered from common CNC headers.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ExcellonProgramInfo {
    /// First `M48` tool-table header line, if present.
    pub header_start_line: Option<usize>,
    /// First `%` or `M95` header terminator, if present.
    pub header_end_line: Option<usize>,
    /// Line where the `M30` end-of-program marker appears, if present.
    pub end_of_program_line: Option<usize>,
}

/// Summary of Excellon unit-declaration evidence.
///
/// IPC-NC-349 drill/rout files rely on machine units and coordinate-format
/// context. HyperDRC normalizes parsed geometry to millimeters, but this
/// summary keeps the source-unit declarations visible so release checks can
/// distinguish explicit metric/inch data from ambiguous or dialect-specific
/// unit text.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ExcellonUnitSummary {
    /// Supported unit declarations seen by the parser.
    pub supported_declarations: usize,
    /// Supported metric declarations, including `METRIC` and `M71`.
    pub metric_declarations: usize,
    /// Supported inch declarations, including `INCH` and `M72`.
    pub inch_declarations: usize,
    /// Unsupported unit-like declarations such as `MILS` or `MM`.
    pub unsupported_declarations: usize,
    /// Conflicting supported unit declarations after the first unit.
    pub conflicts: usize,
    /// Explicit zero-suppression declarations such as `TZ` or `LZ`.
    pub zero_suppression_declarations: usize,
    /// Whether a missing-unit diagnostic was emitted for parsed drill data.
    pub missing_unit_diagnostic: bool,
    /// First valid fixed format from `FILE_FORMAT`, KiCad `FORMAT` or a unit zero mask.
    /// Inspect issues for later conflicts before relying on it.
    pub coordinate_format: Option<ExcellonCoordinateFormat>,
}

/// Summary of Excellon tool-table evidence.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ExcellonToolTableSummary {
    /// Number of distinct nonzero numeric tool IDs with an accepted definition.
    pub defined_tools: usize,
    /// Number of repeated definitions with the same diameter.
    pub duplicate_definitions: usize,
    /// Number of repeated definitions with a different diameter.
    pub redefinitions: usize,
    /// First definitions with a zero or negative millimeter diameter.
    pub non_positive_definitions: usize,
    /// Malformed tool records plus unrecognized G/M instructions counted for compatibility.
    pub invalid_definitions: usize,
}

/// Summary of Excellon routing-command evidence.
///
/// IPC-NC-349 covers numeric control data for drilling and routing. HyperDRC
/// currently keeps route-like records as diagnostics instead of synthesizing
/// slot geometry, so these counters make routed-slot evidence available to
/// package/readiness checks without requiring consumers to rescan issue text.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ExcellonRoutingSummary {
    /// Recognized route records, including circular moves without a separate counter.
    pub commands: usize,
    /// Rapid-position route commands such as `G00` or `G0`.
    pub rapid_moves: usize,
    /// Linear-interpolation route commands such as `G01` or `G1`.
    pub linear_moves: usize,
    /// Routed slot commands such as `G85`.
    pub slot_commands: usize,
    /// Router tool-down commands (`M15`).
    pub tool_down_commands: usize,
    /// Router tool-up commands (`M16`).
    pub tool_up_commands: usize,
}

/// Summary of Excellon drill-hit parsing outcomes.
///
/// IPC-NC-349 drill data can express hits after an active tool selection or as
/// inline tool-coordinate records. HyperDRC keeps this summary so readiness
/// checks can distinguish successfully parsed drill geometry from skipped
/// records that lacked a selected/defined tool or valid coordinate syntax.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ExcellonHitSummary {
    /// Drill hits emitted as geometry.
    pub parsed_hits: usize,
    /// Accepted hits without an inline tool prefix.
    pub active_tool_hits: usize,
    /// Parsed coordinate hits that selected the tool inline.
    pub inline_tool_hits: usize,
    /// Coordinate-like records encountered before any active tool selection.
    pub hits_without_active_tool: usize,
    /// Coordinate-like records that referenced an undefined tool.
    pub hits_with_unknown_tool: usize,
    /// Coordinate-like records that referenced a non-positive-diameter tool.
    pub hits_without_diameter: usize,
    /// Coordinate-like records rejected as malformed.
    pub invalid_coordinate_records: usize,
}

/// Summary of parsed Excellon drill geometry.
///
/// HyperDRC normalizes parsed drill geometry to millimeters while retaining
/// filename-derived plating intent as release-package evidence. IPC-NC-349
/// carries the CNC drill/rout exchange data; IPC-6012D separates plated and
/// unsupported hole fabrication requirements, so this summary keeps diameter
/// and plating coverage visible for downstream drill-table checks.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExcellonDrillSummary {
    /// Parsed drill features emitted as geometry.
    pub parsed_drills: usize,
    /// Parsed drills marked plated from filename/package evidence.
    pub plated_drills: usize,
    /// Hits without a positive plating flag, including unknown filename intent.
    pub non_plated_drills: usize,
    /// Number of distinct exact millimeter diameters among accepted hits.
    pub unique_diameters: usize,
    /// Smallest parsed drill diameter in millimeters.
    pub min_diameter: Option<Scalar>,
    /// Largest parsed drill diameter in millimeters.
    pub max_diameter: Option<Scalar>,
    /// Combined source-grid facts for parsed drill hit coordinates.
    ///
    /// This field preserves Excellon token-grid structure so exact clearance
    /// checks can select an arithmetic package without reconstructing source
    /// precision.
    pub coordinate_grid: SourceGridFacts,
}

#[derive(Clone, Debug)]
/// A recoverable source diagnostic retained alongside successfully parsed hits.
pub struct ExcellonIssue {
    /// One-based input line, or zero for a program-wide missing-unit warning.
    pub line: usize,
    /// Structured reason, including the affected token or value when available.
    pub kind: ExcellonIssueKind,
    /// Trimmed record or declaration, or the source label for a program-wide issue.
    pub detail: String,
}

#[derive(Clone, Debug)]
/// Evidence of ambiguous units, rejected hits, tool conflicts or unsupported operations.
pub enum ExcellonIssueKind {
    /// At least one accepted tool definition preceded a supported unit declaration.
    MissingUnitDeclaration,
    /// Conflicting unit declarations appeared in one file.
    UnitConflict {
        /// First supported declaration in this program.
        existing: ExcellonUnits,
        /// Later conflicting units.
        incoming: ExcellonUnits,
    },
    /// The unit line specified which zeros are retained. Integer fields need width evidence.
    ZeroSuppressionDeclaration {
        /// Raw zero-suppression token such as `TZ` or `LZ`.
        mode: String,
    },
    /// A unit-like declaration was present, but it is not a supported Excellon unit command.
    UnsupportedUnitDeclaration {
        /// Raw unit token such as `MM` or `MILS`.
        token: String,
    },
    /// The first nonzero integer position used the fallback scale with no
    /// field widths. Its interpretation needs source confirmation.
    InferredCoordinateFormat,
    /// Conflicting or malformed fixed-field metadata prevents integer decoding.
    InvalidCoordinateFormat {
        /// Trimmed declaration or comment that failed validation.
        declaration: String,
    },
    /// An unmodeled machine instruction might change the next hit's meaning.
    UnsupportedCommand {
        /// Command text before the first semicolon.
        command: String,
    },
    /// A tool definition could not be parsed.
    InvalidToolDefinition {
        /// Tool identifier.
        tool: String,
        /// Raw diameter token that failed parsing.
        raw_diameter: String,
    },
    /// A tool defined a zero or negative diameter.
    ToolDiameterNotPositive {
        /// Tool identifier.
        tool: String,
        /// Parsed diameter.
        diameter: Scalar,
    },
    /// A tool was defined more than once with the same diameter.
    DuplicateToolDefinition {
        /// Tool identifier.
        tool: String,
        /// Repeated diameter.
        diameter: Scalar,
    },
    /// A tool was redefined with a different diameter.
    ToolRedefinition {
        /// Tool identifier.
        tool: String,
        /// First diameter definition.
        previous: Scalar,
        /// Conflicting millimeter value, recorded but never substituted.
        replacement: Scalar,
    },
    /// A standalone selection changed to a tool with no definition at that line.
    UnknownToolSelection {
        /// Tool identifier.
        tool: String,
    },
    /// A position was read without a selected tool, including after a tool release.
    DrillHitWithoutActiveTool,
    /// A coordinate hit referenced an undefined tool.
    DrillHitWithUnknownTool {
        /// Tool identifier.
        tool: String,
    },
    /// A coordinate hit used a tool whose diameter was invalid.
    DrillHitWithoutDiameter {
        /// Tool identifier.
        tool: String,
    },
    /// A malformed coordinate, missing reference point or lowered router prevented a hit.
    InvalidCoordinate {
        /// Raw line text.
        raw_line: String,
        /// Parse failure reason.
        reason: String,
    },
    /// A routing command was present in the drill file.
    RoutedSlotCommand {
        /// Routing command such as `G00`, `G01`, or `G85`.
        command: String,
    },
}

#[derive(Clone, Debug)]
/// Recovered round holes, parse issues and snapshots of the input evidence.
/// Editing public fields does not recompute summaries or revalidate geometry.
pub struct ExcellonReport {
    /// Display form of the path passed to the parser, potentially lossy for non-UTF-8 paths.
    pub source: String,
    /// Accepted round hits in source order with centers and diameters in millimeters.
    pub drills: Vec<DrillFeature>,
    /// Diagnostics in scan order followed by any file-wide missing-unit warning.
    pub issues: Vec<ExcellonIssue>,
    /// Whether any supported unit declaration occurred before program end.
    pub has_units: bool,
    /// First supported units, even if later declarations changed the active scale.
    pub declared_unit: Option<ExcellonUnits>,
    /// Excellon unit-declaration summary evidence.
    pub unit_summary: ExcellonUnitSummary,
    /// Excellon program header and end-marker evidence.
    pub program: ExcellonProgramInfo,
    /// Excellon tool-table summary evidence.
    pub tool_table: ExcellonToolTableSummary,
    /// Excellon routing-command summary evidence.
    pub routing: ExcellonRoutingSummary,
    /// Excellon drill-hit parsing summary evidence.
    pub hits: ExcellonHitSummary,
    /// Excellon parsed drill-geometry summary evidence.
    pub drill_summary: ExcellonDrillSummary,
}

impl ExcellonReport {
    /// Whether the file adapter saw evidence of missing or ambiguous geometry.
    /// Duplicate definitions preserve the first value. A zero mode alone
    /// does not imply ambiguity, since explicit decimal coordinates take
    /// precedence. A missing width on a nonzero integer has its own issue.
    /// This is a diagnostic filter, not proof of complete dialect support.
    pub fn has_incomplete_geometry(&self) -> bool {
        self.issues.iter().any(|issue| {
            !matches!(
                issue.kind,
                ExcellonIssueKind::DuplicateToolDefinition { .. }
                    | ExcellonIssueKind::ZeroSuppressionDeclaration { .. }
            )
        })
    }
}

impl ExcellonIssueKind {
    /// Render one diagnostic using its original line number and retained operands.
    fn message(&self, line: usize) -> String {
        match self {
            Self::MissingUnitDeclaration => {
                format!("line {line}: no unit declaration was provided before parsed geometry")
            }
            Self::UnitConflict { existing, incoming } => {
                format!(
                    "line {line}: unit declaration changed from {existing:?} to {incoming:?} mid-file"
                )
            }
            Self::ZeroSuppressionDeclaration { mode } => format!(
                "line {line}: zero-suppression declaration {mode:?} is present. Verify the fixed field widths for integer coordinates"
            ),
            Self::UnsupportedUnitDeclaration { token } => format!(
                "line {line}: unsupported Excellon unit declaration {token:?}; parser supports METRIC/INCH and M71/M72 unit commands"
            ),
            Self::InferredCoordinateFormat => format!(
                "line {line}: nonzero integer coordinate without field widths. Check the inferred Excellon scale"
            ),
            Self::InvalidCoordinateFormat { declaration } => format!(
                "line {line}: invalid or conflicting Excellon coordinate format {declaration:?}"
            ),
            Self::UnsupportedCommand { command } => {
                format!("line {line}: unsupported Excellon instruction {command:?}")
            }
            Self::InvalidToolDefinition { tool, raw_diameter } => {
                format!("line {line}: tool {tool} has invalid diameter token {raw_diameter:?}")
            }
            Self::ToolDiameterNotPositive { tool, diameter } => {
                format!("line {line}: tool {tool} defines non-positive diameter {diameter}")
            }
            Self::DuplicateToolDefinition { tool, diameter } => {
                format!("line {line}: tool {tool} is redefined with the same diameter {diameter}")
            }
            Self::ToolRedefinition {
                tool,
                previous,
                replacement,
            } => format!("line {line}: tool {tool} is redefined from {previous} to {replacement}"),
            Self::UnknownToolSelection { tool } => {
                format!("line {line}: selected tool {tool} has no definition yet")
            }
            Self::DrillHitWithoutActiveTool => {
                format!("line {line}: drill hit encountered before any tool selection")
            }
            Self::DrillHitWithUnknownTool { tool } => {
                format!("line {line}: drill hit uses tool {tool} which is undefined")
            }
            Self::DrillHitWithoutDiameter { tool } => {
                format!(
                    "line {line}: tool {tool} has a non-positive diameter and produced no drill"
                )
            }
            Self::InvalidCoordinate { raw_line, reason } => {
                format!("line {line}: cannot parse drill coordinate in {raw_line:?}: {reason}")
            }
            Self::RoutedSlotCommand { command } => format!(
                "line {line}: Excellon routing command {command} is present; review exact routed-slot geometry against the fabrication drill/rout report"
            ),
        }
    }
}

impl ExcellonIssue {
    /// Format the line and structured reason, omitting the separate source detail.
    pub fn message(&self) -> String {
        self.kind.message(self.line)
    }
}

/// Read a UTF-8 program and retain the path as the report label and source of plating intent.
/// File access and decoding failures return an error with path context. Recoverable
/// syntax or geometry problems appear in [`ExcellonReport::issues`].
pub fn load_excellon_report(path: &Path) -> Result<ExcellonReport> {
    let text = std::fs::read_to_string(path)
        .with_context(|| format!("failed to read {}", path.display()))?;
    Ok(parse_excellon_report(&text, path))
}

/// Read just the recovered round hits. File and UTF-8 errors propagate. This
/// convenience discards parse diagnostics, so empty or partial output cannot
/// establish absence of holes. Use [`load_excellon_report`] to check the import.
pub fn load_excellon(path: &Path) -> Result<Vec<DrillFeature>> {
    Ok(load_excellon_report(path)?.drills)
}

/// Recover round hits from inline text with no filename plating evidence.
/// This discards issues and can return partial geometry. Use
/// [`parse_excellon_report`] to distinguish rejected records from absent hits.
pub fn parse_excellon(input: &str) -> Vec<DrillFeature> {
    parse_excellon_report(input, Path::new("<inline-excellon>")).drills
}

/// Parse one program through the first `M30`. Only the path label is used.
/// Uppercase T records define or select a tool, optionally with an inline
/// position. Leading zeros in tool numbers are insignificant. The first
/// definition wins. Unit changes affect new coordinates and definitions
/// only. Before a supported declaration the provisional scale is 1 mm.
///
/// Positions start at work zero. `G90` selects absolute input and `G91`
/// incremental input. Omitted axes retain their coordinates. Unresolved or
/// routed moves invalidate the point until a complete absolute pair arrives.
/// Route records are diagnostics and do not produce slot geometry.
///
/// Read explicit decimals as exact rationals. For integer coordinates,
/// `FILE_FORMAT=i:d`, KiCad `FORMAT={i:d/…}` and unit zero masks supply
/// widths. With `LZ` fill omitted trailing zeros. Otherwise fill leading
/// zeros. Invalid or conflicting widths reject later integer fields. In
/// the absence of a format, and for tool diameters, integers of up to
/// three digits are whole units and longer fields have three implied places.
/// The first nonzero coordinate using this convention raises
/// [`ExcellonIssueKind::InferredCoordinateFormat`].
///
/// The parser handles a subset of machine records. Unknown metadata may be
/// ignored. Inspect issues and check the source dialect before using the
/// result. Stored hits and issues grow with input and exact arithmetic has
/// no parser-wide work or memory bound.
pub fn parse_excellon_report(input: &str, source: &Path) -> ExcellonReport {
    let mut tool_diameter = HashMap::<String, Scalar>::new();
    let mut position = Position::default();
    let mut invalid_format = false;
    let mut inferred_format = false;
    let mut leading_zeros = false;
    let mut routing_down = false;
    let mut current_tool: Option<String> = None;
    let mut drills = Vec::new();
    let mut issues = Vec::new();
    let mut has_units = false;
    let mut units_scale = Scalar::one();
    let mut declared_unit = None;
    let mut unit_summary = ExcellonUnitSummary::default();
    let mut program = ExcellonProgramInfo::default();
    let mut tool_table = ExcellonToolTableSummary::default();
    let mut routing = ExcellonRoutingSummary::default();
    let mut hits = ExcellonHitSummary::default();
    let mut drill_summary = ExcellonDrillSummary::default();
    let mut unique_diameters = Vec::<Scalar>::new();
    // IPC-NC-349 carries the CNC drill/rout data, while IPC-6012D separates
    // plated-through and unsupported hole fabrication requirements. Common CAM
    // packages encode that split in the drill sidecar filename, so HyperDRC
    // propagates conservative filename evidence into `DrillFeature::plated`.
    let plated = infer_excellon_plating_intent(source)
        .is_some_and(|intent| intent == ExcellonPlatingIntent::Plated);

    for (index, raw_line) in input.lines().enumerate() {
        let line_number = index + 1;
        let stripped = raw_line.trim();
        if let Some(width) = coordinate_format_comment(stripped) {
            if !register_format(&mut unit_summary, width) {
                invalid_format = true;
                issues.push(ExcellonIssue {
                    line: line_number,
                    kind: ExcellonIssueKind::InvalidCoordinateFormat {
                        declaration: stripped.to_owned(),
                    },
                    detail: stripped.to_owned(),
                });
            }
            continue;
        }
        if stripped.is_empty() || stripped.starts_with(';') {
            continue;
        }

        let normalized = stripped.split(';').next().unwrap_or_default().trim();
        if normalized.is_empty() {
            continue;
        }

        if normalized == "M48" {
            // IPC-NC-349 defines the CNC drill/rout transfer syntax that
            // Excellon-style files use. `M48` starts the tool-table header; the
            // geometry checks do not need the header block itself, but preserving
            // its presence helps package-readiness diagnostics distinguish a
            // structured drill file from loose coordinate fragments.
            program.header_start_line = program.header_start_line.or(Some(line_number));
            continue;
        }

        if matches!(normalized, "%" | "M95") {
            program.header_end_line = program.header_end_line.or(Some(line_number));
            continue;
        }

        if normalized == "M30" {
            program.end_of_program_line = Some(line_number);
            break;
        }

        match normalized {
            "M47" | "FMAT,2" => continue,
            "G90" | "ICI,OFF" => {
                position.incremental = false;
                continue;
            }
            "G91" | "ICI,ON" => {
                position.incremental = true;
                continue;
            }
            "G05" | "G5" => {
                routing_down = false;
                continue;
            }
            _ => {}
        }

        if let Some(command) = parse_routed_slot_command(normalized) {
            position.point = None;
            match command {
                "M15" => routing_down = true,
                "M16" | "G85" => routing_down = false,
                _ => {}
            }
            // IPC-NC-349 defines CNC data for both drilling and routing. When a
            // nominal Excellon sidecar contains route commands, HyperDRC keeps
            // later drill-hit parsing deterministic but emits a readiness
            // diagnostic because slot width/end-radius/slot-to-copper checks
            // need exact routed-path geometry rather than isolated hole hits.
            routing.count(command);
            issues.push(ExcellonIssue {
                line: line_number,
                kind: ExcellonIssueKind::RoutedSlotCommand {
                    command: command.to_owned(),
                },
                detail: normalized.to_string(),
            });
            continue;
        }

        if let Some(unit_directive) = parse_unit_directive(normalized) {
            let units = match unit_directive {
                UnitDirective::Supported(units) => units,
                UnitDirective::Unsupported(token) => {
                    // IPC-NC-349 defines the machine transfer syntax, but CAM
                    // exporters sometimes use informal unit labels. Preserve
                    // the package run and emit explicit evidence instead of
                    // silently interpreting non-standard unit text.
                    unit_summary.unsupported_declarations += 1;
                    issues.push(ExcellonIssue {
                        line: line_number,
                        kind: ExcellonIssueKind::UnsupportedUnitDeclaration { token },
                        detail: normalized.to_string(),
                    });
                    continue;
                }
            };
            for field in normalized.split(',').skip(1).map(str::trim) {
                if field.starts_with('0') && !register_format(&mut unit_summary, field) {
                    invalid_format = true;
                    issues.push(ExcellonIssue {
                        line: line_number,
                        kind: ExcellonIssueKind::InvalidCoordinateFormat {
                            declaration: normalized.to_owned(),
                        },
                        detail: normalized.to_owned(),
                    });
                }
            }
            if let Some(mode) = parse_zero_suppression(normalized) {
                leading_zeros = matches!(mode.as_str(), "LZ" | "LEADING");
                // Excellon zero suppression and coordinate-format declarations
                // affect how integer hit records are decoded. HyperDRC keeps a
                // deterministic fixed-decimal fallback for geometry continuity,
                // but emits a diagnostic so the fabrication drill report remains
                // the source of truth before release.
                unit_summary.zero_suppression_declarations += 1;
                issues.push(ExcellonIssue {
                    line: line_number,
                    kind: ExcellonIssueKind::ZeroSuppressionDeclaration { mode },
                    detail: normalized.to_string(),
                });
            }
            let incoming_scale = match units {
                ExcellonUnits::Metric => {
                    unit_summary.metric_declarations += 1;
                    Scalar::one()
                }
                ExcellonUnits::Inch => {
                    unit_summary.inch_declarations += 1;
                    "25.4".parse().expect("fixed unit scale must parse")
                }
            };
            unit_summary.supported_declarations += 1;
            if let Some(existing) = declared_unit {
                if existing != units {
                    unit_summary.conflicts += 1;
                    issues.push(ExcellonIssue {
                        line: line_number,
                        kind: ExcellonIssueKind::UnitConflict {
                            existing,
                            incoming: units,
                        },
                        detail: normalized.to_string(),
                    });
                }
            } else {
                has_units = true;
                declared_unit = Some(units);
            }
            units_scale = incoming_scale;
            continue;
        }

        if let Some((tool, diameter)) = parse_tool_definition(normalized, &units_scale) {
            if !has_units {
                unit_summary.missing_unit_diagnostic = true;
            }
            let raw_tool = tool_key(&tool).to_owned();
            match tool_diameter.get(&raw_tool) {
                Some(previous) if crate::scalar::eq(previous, &diameter) => {
                    tool_table.duplicate_definitions += 1;
                    issues.push(ExcellonIssue {
                        line: line_number,
                        kind: ExcellonIssueKind::DuplicateToolDefinition {
                            tool,
                            diameter: diameter.clone(),
                        },
                        detail: normalized.to_string(),
                    });
                }
                Some(previous) => {
                    tool_table.redefinitions += 1;
                    issues.push(ExcellonIssue {
                        line: line_number,
                        kind: ExcellonIssueKind::ToolRedefinition {
                            tool: tool.clone(),
                            previous: previous.clone(),
                            replacement: diameter.clone(),
                        },
                        detail: normalized.to_string(),
                    });
                }
                None => {
                    if crate::scalar::le(&diameter, &Scalar::zero()) {
                        tool_table.non_positive_definitions += 1;
                        issues.push(ExcellonIssue {
                            line: line_number,
                            kind: ExcellonIssueKind::ToolDiameterNotPositive {
                                tool: tool.clone(),
                                diameter: diameter.clone(),
                            },
                            detail: normalized.to_string(),
                        });
                    }
                }
            }

            // Keep the first definition to keep downstream geometry deterministic. Any
            // redefinition is surfaced as a readiness issue instead.
            tool_diameter.entry(raw_tool).or_insert(diameter);
            tool_table.defined_tools = tool_diameter.len();
            continue;
        }

        // A rejected definition must never silently change the active tool.
        let (fields, inline) = if normalized.starts_with('T') {
            let (tool, tail) = tool_prefix(normalized);
            if tool == "T" || !(tail.is_empty() || tail.starts_with(['X', 'Y'])) {
                tool_table.invalid_definitions += 1;
                issues.push(ExcellonIssue {
                    line: line_number,
                    kind: ExcellonIssueKind::InvalidToolDefinition {
                        tool: tool.to_owned(),
                        raw_diameter: tail.strip_prefix('C').unwrap_or(tail).to_owned(),
                    },
                    detail: normalized.to_owned(),
                });
                if tail.contains(['X', 'Y']) {
                    hits.invalid_coordinate_records += 1;
                    position.point = None;
                }
                continue;
            }
            let key = tool_key(tool);
            let changed = current_tool.as_deref().map(tool_key) != Some(key);
            current_tool = (!key.is_empty()).then(|| tool.to_owned());
            if tail.is_empty() {
                if changed
                    && let Some(active) = &current_tool
                    && !tool_diameter.contains_key(tool_key(active))
                {
                    issues.push(ExcellonIssue {
                        line: line_number,
                        kind: ExcellonIssueKind::UnknownToolSelection {
                            tool: tool.to_owned(),
                        },
                        detail: normalized.to_owned(),
                    });
                }
                continue;
            }
            (tail, true)
        } else if normalized.contains(['X', 'Y']) {
            (normalized, false)
        } else {
            if normalized.starts_with(['G', 'M', 'R']) || normalized.starts_with("ICI,") {
                // Preserve the historical counter for unrecognized G/M records.
                tool_table.invalid_definitions += usize::from(normalized.starts_with(['G', 'M']));
                position.point = None;
                issues.push(ExcellonIssue {
                    line: line_number,
                    kind: ExcellonIssueKind::UnsupportedCommand {
                        command: normalized.to_owned(),
                    },
                    detail: normalized.to_owned(),
                });
            }
            continue;
        };

        let coordinate = if routing_down {
            None
        } else {
            position.resolve(
                fields,
                &units_scale,
                unit_summary.coordinate_format,
                leading_zeros,
                invalid_format,
            )
        };
        let Some(coordinate) = coordinate else {
            position.point = None;
            hits.invalid_coordinate_records += 1;
            issues.push(ExcellonIssue {
                line: line_number,
                kind: ExcellonIssueKind::InvalidCoordinate {
                    raw_line: normalized.to_owned(),
                    reason: if routing_down {
                        "router is down"
                    } else {
                        "invalid or unresolved X/Y position"
                    }
                    .to_owned(),
                },
                detail: normalized.to_owned(),
            });
            continue;
        };
        if !inferred_format
            && unit_summary.coordinate_format.is_none()
            && fields.split(['X', 'Y']).any(|field| {
                !field.contains('.') && field.bytes().any(|byte| matches!(byte, b'1'..=b'9'))
            })
        {
            inferred_format = true;
            issues.push(ExcellonIssue {
                line: line_number,
                kind: ExcellonIssueKind::InferredCoordinateFormat,
                detail: normalized.to_owned(),
            });
        }
        let rejected = match &current_tool {
            None => {
                hits.hits_without_active_tool += 1;
                ExcellonIssueKind::DrillHitWithoutActiveTool
            }
            Some(tool) => match tool_diameter.get(tool_key(tool)) {
                None => {
                    hits.hits_with_unknown_tool += 1;
                    ExcellonIssueKind::DrillHitWithUnknownTool { tool: tool.clone() }
                }
                Some(diameter) if crate::scalar::le(diameter, &Scalar::zero()) => {
                    hits.hits_without_diameter += 1;
                    ExcellonIssueKind::DrillHitWithoutDiameter { tool: tool.clone() }
                }
                Some(diameter) => {
                    if inline {
                        hits.inline_tool_hits += 1;
                    } else {
                        hits.active_tool_hits += 1;
                    }
                    hits.parsed_hits += 1;
                    let drill = DrillFeature {
                        location: coordinate.value,
                        diameter: diameter.clone(),
                        net: None,
                        plated,
                    };
                    record_drill(
                        &mut drills,
                        &mut drill_summary,
                        &mut unique_diameters,
                        drill,
                        diameter,
                        coordinate.grid,
                    );
                    continue;
                }
            },
        };
        issues.push(ExcellonIssue {
            line: line_number,
            kind: rejected,
            detail: normalized.to_owned(),
        });
    }

    if unit_summary.missing_unit_diagnostic {
        issues.push(ExcellonIssue {
            line: 0,
            kind: ExcellonIssueKind::MissingUnitDeclaration,
            detail: source.display().to_string(),
        });
    }
    drill_summary.unique_diameters = unique_diameters.len();

    log::trace!(
        "excellon parse: drills={} issues={} units={} supported_unit_declarations={} metric_unit_declarations={} inch_unit_declarations={} unsupported_unit_declarations={} unit_conflicts={} zero_suppression_declarations={} missing_unit_diagnostic={} drill_summary_drills={} plated_drills={} non_plated_drills={} unique_diameters={} min_diameter_mm={:?} max_diameter_mm={:?} tools={} duplicate_tools={} redefined_tools={} non_positive_tools={} invalid_tool_records={} parsed_hits={} active_tool_hits={} inline_tool_hits={} hits_without_active_tool={} hits_with_unknown_tool={} hits_without_diameter={} invalid_coordinate_records={} route_commands={} route_rapid_moves={} route_linear_moves={} route_slot_commands={} route_tool_down={} route_tool_up={} header_start={} header_end={} end_of_program={}",
        drills.len(),
        issues.len(),
        declared_unit.is_some(),
        unit_summary.supported_declarations,
        unit_summary.metric_declarations,
        unit_summary.inch_declarations,
        unit_summary.unsupported_declarations,
        unit_summary.conflicts,
        unit_summary.zero_suppression_declarations,
        unit_summary.missing_unit_diagnostic,
        drill_summary.parsed_drills,
        drill_summary.plated_drills,
        drill_summary.non_plated_drills,
        drill_summary.unique_diameters,
        drill_summary.min_diameter,
        drill_summary.max_diameter,
        tool_table.defined_tools,
        tool_table.duplicate_definitions,
        tool_table.redefinitions,
        tool_table.non_positive_definitions,
        tool_table.invalid_definitions,
        hits.parsed_hits,
        hits.active_tool_hits,
        hits.inline_tool_hits,
        hits.hits_without_active_tool,
        hits.hits_with_unknown_tool,
        hits.hits_without_diameter,
        hits.invalid_coordinate_records,
        routing.commands,
        routing.rapid_moves,
        routing.linear_moves,
        routing.slot_commands,
        routing.tool_down_commands,
        routing.tool_up_commands,
        program.header_start_line.is_some(),
        program.header_end_line.is_some(),
        program.end_of_program_line.is_some()
    );

    ExcellonReport {
        source: source.display().to_string(),
        drills,
        issues,
        has_units,
        declared_unit,
        unit_summary,
        program,
        tool_table,
        routing,
        hits,
        drill_summary,
    }
}

/// Append an accepted hit, combine its grid with earlier evidence and
/// update extrema and distinct values. Parsed diameters are exact rationals.
fn record_drill(
    drills: &mut Vec<DrillFeature>,
    summary: &mut ExcellonDrillSummary,
    unique_diameters: &mut Vec<Scalar>,
    drill: DrillFeature,
    exact_diameter: &Scalar,
    coordinate_grid: SourceGridFacts,
) {
    summary.coordinate_grid = if summary.parsed_drills == 0 {
        coordinate_grid
    } else {
        summary.coordinate_grid.combine(coordinate_grid)
    };
    summary.parsed_drills += 1;
    if drill.plated {
        summary.plated_drills += 1;
    } else {
        summary.non_plated_drills += 1;
    }
    summary.min_diameter = Some(summary.min_diameter.as_ref().map_or_else(
        || exact_diameter.clone(),
        |current| {
            hyperlimit::real_min(current, exact_diameter, crate::PREDICATE_POLICY)
                .value()
                .expect("parsed Excellon diameters have a decidable minimum")
                .clone()
        },
    ));
    summary.max_diameter = Some(summary.max_diameter.as_ref().map_or_else(
        || exact_diameter.clone(),
        |current| {
            hyperlimit::real_max(current, exact_diameter, crate::PREDICATE_POLICY)
                .value()
                .expect("parsed Excellon diameters have a decidable maximum")
                .clone()
        },
    ));
    if !unique_diameters
        .iter()
        .any(|value| crate::scalar::eq(value, exact_diameter))
    {
        unique_diameters.push(exact_diameter.clone());
    }
    drills.push(drill);
}

impl ExcellonRoutingSummary {
    /// Count each recognized record once and update a subcounter where available.
    fn count(&mut self, command: &str) {
        self.commands += 1;
        match command {
            "G00" | "G0" => self.rapid_moves += 1,
            "G01" | "G1" => self.linear_moves += 1,
            "G85" => self.slot_commands += 1,
            "M15" => self.tool_down_commands += 1,
            "M16" => self.tool_up_commands += 1,
            _ => {}
        }
    }
}

/// Infer plated/non-plated intent from a drill sidecar path.
///
/// Inspect the final filename only. Match ASCII tokens such as `PTH`,
/// `NPTH`, `non-plated` and `plated` ignoring case. Non-plated evidence
/// wins conflicts. No recognized token yields `None`.
pub fn infer_excellon_plating_intent(source: &Path) -> Option<ExcellonPlatingIntent> {
    let normalized = source.file_name()?.to_string_lossy().to_ascii_lowercase();
    let tokens = normalized
        .split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|token| !token.is_empty())
        .collect::<Vec<_>>();

    if tokens.iter().any(|token| {
        matches!(
            *token,
            "npth" | "npt" | "nonplated" | "nonplatedthrough" | "unplated"
        )
    }) || tokens.windows(2).any(|pair| pair == ["non", "plated"])
    {
        return Some(ExcellonPlatingIntent::NonPlated);
    }
    if tokens.iter().any(|token| {
        matches!(
            *token,
            "pth" | "pt" | "plated" | "platedthrough" | "platedthru"
        )
    }) {
        return Some(ExcellonPlatingIntent::Plated);
    }
    None
}

/// Separate recognized scale changes from unit-like text needing review.
enum UnitDirective {
    /// Apply this scale to subsequent dimensional inputs.
    Supported(
        /// Source measurement system selected by the record.
        ExcellonUnits,
    ),
    /// Keep the current scale and warn about this declaration.
    Unsupported(
        /// Uppercase spelling before any comma.
        String,
    ),
}

/// Classify the first comma-separated field without guessing a scale
/// for nonstandard unit labels. Return `None` for unrelated records.
fn parse_unit_directive(line: &str) -> Option<UnitDirective> {
    let token = line.split(',').next()?.trim().to_ascii_uppercase();
    match token.as_str() {
        "METRIC" | "M71" => Some(UnitDirective::Supported(ExcellonUnits::Metric)),
        "INCH" | "M72" => Some(UnitDirective::Supported(ExcellonUnits::Inch)),
        "MM" | "MILLIMETER" | "MILLIMETERS" | "MIL" | "MILS" | "IMPERIAL" => {
            Some(UnitDirective::Unsupported(token))
        }
        _ => None,
    }
}

/// Find the first recognized zero mode after the unit keyword.
fn parse_zero_suppression(line: &str) -> Option<String> {
    line.split(',')
        .skip(1)
        .map(str::trim)
        .map(str::to_ascii_uppercase)
        .find(|token| matches!(token.as_str(), "TZ" | "LZ" | "TRAILING" | "LEADING"))
}

/// Identify motion and cutter records, including a G85 between slot endpoints.
fn parse_routed_slot_command(line: &str) -> Option<&str> {
    if matches!(line, "M15" | "M16") {
        return Some(line);
    }
    let start = line.find('G')?;
    let tail = &line[start + 1..];
    let len = tail.bytes().take_while(u8::is_ascii_digit).count();
    let command = &line[start..start + 1 + len];
    match command {
        "G85" => Some(command),
        "G0" | "G00" | "G1" | "G01" | "G2" | "G02" | "G3" | "G03" if start == 0 => Some(command),
        _ => None,
    }
}

/// Split a T record at the end of its ASCII tool number.
fn tool_prefix(line: &str) -> (&str, &str) {
    let end = 1 + line[1..].bytes().take_while(u8::is_ascii_digit).count();
    let (tool, tail) = line.split_at(end);
    (tool, tail.trim_start())
}

/// Canonical lookup key for a numeric tool identifier. Zero releases the tool.
fn tool_key(tool: &str) -> &str {
    tool[1..].trim_start_matches('0')
}

/// Read a T-number and C-diameter, allowing numeric F and S machine
/// settings after the dimension. Only the diameter enters the geometry.
fn parse_tool_definition(line: &str, units_scale: &Scalar) -> Option<(String, Scalar)> {
    if !line.starts_with('T') {
        return None;
    }
    let (tool, tail) = tool_prefix(line);
    if tool.len() < 2 || tool_key(tool).is_empty() {
        return None;
    }
    let mut parts = tail.strip_prefix('C')?.split(['F', 'S']);
    let diameter = parse_number_source(parts.next()?, None, false, false)?.value;
    for field in parts {
        if field.is_empty() || !field.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
    }
    Some((tool.to_owned(), diameter * units_scale))
}

/// Absolute millimeter center and all source denominators used to derive it.
#[derive(Clone, Debug, PartialEq)]
struct ExcellonCoordinate {
    /// Board X and Y in millimeters.
    value: [Scalar; 2],
    /// Grid of the original fields before unit conversion.
    grid: SourceGridFacts,
}

/// Current machine point. A malformed or routed position breaks the chain
/// until the next complete absolute pair.
struct Position {
    /// G91 or ICI,ON adds both deltas to the current point.
    incremental: bool,
    /// Absent when a previous move left the position unknown.
    point: Option<ExcellonCoordinate>,
}

impl Default for Position {
    /// Start at program zero in absolute mode.
    fn default() -> Self {
        Self {
            incremental: false,
            point: Some(ExcellonCoordinate {
                value: [Scalar::zero(), Scalar::zero()],
                grid: SourceGridFacts::source_grid(SourceUnit::Excellon, 1),
            }),
        }
    }
}

impl Position {
    /// Parse one or two distinct axes in either order. Scale only new
    /// fields, preserving previously established millimeter coordinates.
    fn resolve(
        &mut self,
        line: &str,
        scale: &Scalar,
        format: Option<ExcellonCoordinateFormat>,
        leading_zeros: bool,
        invalid_format: bool,
    ) -> Option<ExcellonCoordinate> {
        let mut rest = line;
        let mut axes = [None, None];
        while !rest.is_empty() {
            let axis = match rest.as_bytes()[0] {
                b'X' => 0,
                b'Y' => 1,
                _ => return None,
            };
            if axes[axis].is_some() {
                return None;
            }
            rest = &rest[1..];
            let end = rest.find(['X', 'Y']).unwrap_or(rest.len());
            axes[axis] = Some(parse_number_source(
                &rest[..end],
                format,
                leading_zeros,
                invalid_format,
            )?);
            rest = &rest[end..];
        }
        let point = if !self.incremental
            && let [Some(x), Some(y)] = &axes
        {
            ExcellonCoordinate {
                value: [&x.value * scale, &y.value * scale],
                grid: x.grid.combine(y.grid),
            }
        } else {
            let mut previous = self.point.clone()?;
            for (axis, coordinate) in axes.into_iter().enumerate() {
                if let Some(c) = coordinate {
                    let mm = c.value * scale;
                    previous.value[axis] = if self.incremental {
                        &previous.value[axis] + mm
                    } else {
                        mm
                    };
                    previous.grid = previous.grid.combine(c.grid);
                }
            }
            previous
        };
        self.point = Some(point.clone());
        Some(point)
    }
}

/// Read a signed decimal or fixed field with a single optional sign.
/// A decimal point overrides the grid. Leading zeros retained (LZ)
/// requires right padding. Without width evidence, retain the historic
/// convention of three implied places for four or more digits.
fn parse_number_source(
    raw: &str,
    format: Option<ExcellonCoordinateFormat>,
    leading_zeros: bool,
    invalid_format: bool,
) -> Option<SourceScalar> {
    let raw = raw.trim();
    let digits = raw.strip_prefix(['+', '-']).unwrap_or(raw);
    if !digits.bytes().any(|b| b.is_ascii_digit())
        || !digits.bytes().all(|b| b.is_ascii_digit() || b == b'.')
    {
        return None;
    }
    if digits.contains('.') {
        return SourceScalar::parse(SourceUnit::Excellon, raw);
    }
    if invalid_format {
        return None;
    }
    let mut normalized = digits.to_owned();
    let decimals = if let Some(format) = format {
        let width = usize::from(format.integer_digits) + usize::from(format.decimal_digits);
        if digits.len() > width {
            return None;
        }
        if leading_zeros {
            normalized.extend(std::iter::repeat_n('0', width - digits.len()));
        }
        usize::from(format.decimal_digits)
    } else if digits.len() <= 3 {
        return SourceScalar::parse(SourceUnit::Excellon, raw);
    } else {
        3
    };
    if normalized.len() <= decimals {
        normalized = format!("{normalized:0>width$}", width = decimals + 1);
    }
    normalized.insert(normalized.len() - decimals, '.');
    if raw.starts_with('-') {
        normalized.insert(0, '-');
    }
    SourceScalar::parse(SourceUnit::Excellon, &normalized)
}

/// Extract HyperCircuit or KiCad fixed widths. KiCad's `-:-` denotes
/// explicit decimals, so it supplies no implied grid.
fn coordinate_format_comment(line: &str) -> Option<&str> {
    let body = line.strip_prefix(';')?.trim();
    if let Some(value) = body.strip_prefix("FILE_FORMAT=") {
        return Some(value.trim());
    }
    let value = body.strip_prefix("FORMAT={")?.split('/').next()?.trim();
    (value != "-:-").then_some(value)
}

/// Keep the first valid width pair. Reject inconsistent repetitions,
/// malformed zero masks and fields outside the positive u8 range.
fn register_format(summary: &mut ExcellonUnitSummary, raw: &str) -> bool {
    let parsed = if let Some((i, d)) = raw.split_once(':') {
        i.trim().parse::<u8>().ok().zip(d.trim().parse::<u8>().ok())
    } else if let Some((i, d)) = raw.split_once('.')
        && i.bytes().chain(d.bytes()).all(|b| b == b'0')
    {
        u8::try_from(i.len()).ok().zip(u8::try_from(d.len()).ok())
    } else {
        None
    };
    let Some((integer_digits, decimal_digits)) = parsed else {
        return false;
    };
    if integer_digits == 0 || decimal_digits == 0 {
        return false;
    }
    let width = ExcellonCoordinateFormat {
        integer_digits,
        decimal_digits,
    };
    *summary.coordinate_format.get_or_insert(width) == width
}

/// Exercise exact unit conversion, positioning, tool state and partial recovery.
#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use crate::Scalar;
    use crate::geometry::{SourceGridFacts, SourceUnit};

    use super::{
        ExcellonIssueKind, ExcellonPlatingIntent, infer_excellon_plating_intent, parse_excellon,
        parse_excellon_report,
    };

    /// Recover a metric center and the thousandth-unit grid from six-digit fields.
    #[test]
    fn parses_metric_tool_hits() {
        let report = parse_excellon_report(
            r#"
            M48
            METRIC,TZ
            T01C0.600
            %
            T01
            X010000Y020000
            M30
            "#,
            std::path::Path::new("metric.drl"),
        );

        assert_eq!(report.drills.len(), 1);
        assert_eq!(report.drills[0].diameter, crate::scalar::scalar("0.6"));
        assert_eq!(
            report.drills[0].location,
            [crate::scalar::scalar("10"), crate::scalar::scalar("20")]
        );
        assert_eq!(
            report.drill_summary.coordinate_grid,
            SourceGridFacts::source_grid(SourceUnit::Excellon, 1_000)
        );
    }

    /// Respect the declared six-place grid even when a shorter scale looks plausible.
    #[test]
    fn declared_six_decimal_coordinate_format_controls_integer_hit_scaling() {
        let report = parse_excellon_report(
            r#"
            M48
            ;FILE_FORMAT=4:6
            METRIC,TZ
            T01C0.600000
            %
            T01
            X0010000000Y0005000000
            M30
            "#,
            std::path::Path::new("hypercircuit-PTH.drl"),
        );

        assert_eq!(
            report.unit_summary.coordinate_format,
            Some(super::ExcellonCoordinateFormat {
                integer_digits: 4,
                decimal_digits: 6,
            })
        );
        assert_eq!(
            report.drills[0].location,
            [crate::scalar::scalar("10"), crate::scalar::scalar("5")]
        );
        assert_eq!(
            report.drill_summary.coordinate_grid,
            SourceGridFacts::source_grid(SourceUnit::Excellon, 1_000_000)
        );
    }

    /// Recognize a HyperCircuit route without turning motion records into invalid tools.
    #[test]
    fn hypercircuit_style_routed_slot_program_retains_structure_without_false_tool_errors() {
        let report = parse_excellon_report(
            r#"
            M48
            ;FILE_FORMAT=4:6
            METRIC,TZ
            T01C1.000000
            %
            G90
            G05
            T01
            G00X0004000000Y0005000000
            M15
            G01X0006000000Y0005000000
            M16
            G05
            M30
            "#,
            std::path::Path::new("board-NPTH.drl"),
        );

        assert_eq!(report.routing.rapid_moves, 1);
        assert_eq!(report.routing.linear_moves, 1);
        assert_eq!(report.routing.tool_down_commands, 1);
        assert_eq!(report.routing.tool_up_commands, 1);
        assert_eq!(report.tool_table.invalid_definitions, 0);
        assert!(!report.issues.iter().any(|issue| {
            matches!(issue.kind, ExcellonIssueKind::InvalidToolDefinition { .. })
        }));
    }

    /// Keep hit geometry and the explicit leading-zero mode warning together.
    #[test]
    fn reports_zero_suppression_declarations_without_dropping_geometry() {
        let report = parse_excellon_report(
            r#"
            M48
            METRIC,LZ
            T01C0.600
            %
            T01
            X010000Y020000
            M30
            "#,
            std::path::Path::new("test"),
        );

        assert_eq!(report.drills.len(), 1);
        assert!(report.issues.iter().any(|issue| {
            matches!(
                issue.kind,
                ExcellonIssueKind::ZeroSuppressionDeclaration { .. }
            )
        }));
    }

    /// Record original one-based structure lines, including blank lines.
    #[test]
    fn preserves_program_structure_markers_without_diagnostics() {
        let report = parse_excellon_report(
            r#"
            M48
            METRIC
            T01C0.600
            %
            T01
            X010000Y020000
            M30
            "#,
            std::path::Path::new("structured.drl"),
        );

        assert_eq!(report.program.header_start_line, Some(2));
        assert_eq!(report.program.header_end_line, Some(5));
        assert_eq!(report.program.end_of_program_line, Some(8));
        assert_eq!(report.drills.len(), 1);
        assert!(
            !report
                .issues
                .iter()
                .any(|issue| matches!(issue.kind, ExcellonIssueKind::InvalidToolDefinition { .. })),
            "M48/%/M30 program markers should not be reported as malformed tools"
        );
    }

    /// Distinguish a missing selection from a selection with no tool definition.
    #[test]
    fn ignores_hits_before_tool_selection_or_definition() {
        let report = parse_excellon_report(
            r#"
            METRIC,TZ
            X010000Y020000
            T01
            X010000Y020000
            "#,
            std::path::Path::new("test"),
        );

        assert_eq!(report.drills.len(), 0);
        assert_eq!(report.hits.hits_without_active_tool, 1);
        assert_eq!(report.hits.hits_with_unknown_tool, 1);
        assert!(
            report
                .issues
                .iter()
                .any(|issue| matches!(issue.kind, ExcellonIssueKind::DrillHitWithoutActiveTool))
        );
    }

    /// Scale both diameter and center by the exact inch ratio.
    #[test]
    fn parses_inches_as_millimeters() {
        let drills = parse_excellon(
            r#"
            INCH,TZ
            T01C0.010
            T01
            X001000Y002000
            "#,
        );

        assert_eq!(drills.len(), 1);
        assert_eq!(drills[0].diameter, crate::scalar::scalar("0.254"));
        assert_eq!(drills[0].location[0], crate::scalar::scalar("25.4"));
        assert_eq!(drills[0].location[1], crate::scalar::scalar("50.8"));
    }

    /// Apply the M-code scale changes and count them as supported declarations.
    #[test]
    fn parses_m71_and_m72_unit_commands() {
        let metric_report = parse_excellon_report(
            r#"
            M48
            M71
            T01C0.600
            %
            T01
            X010000Y020000
            M30
            "#,
            std::path::Path::new("metric-m71.drl"),
        );
        let inch_report = parse_excellon_report(
            r#"
            M48
            M72
            T01C0.010
            %
            T01
            X001000Y002000
            M30
            "#,
            std::path::Path::new("inch-m72.drl"),
        );

        assert_eq!(
            metric_report.declared_unit,
            Some(super::ExcellonUnits::Metric)
        );
        assert_eq!(metric_report.unit_summary.supported_declarations, 1);
        assert_eq!(metric_report.unit_summary.metric_declarations, 1);
        assert_eq!(metric_report.unit_summary.inch_declarations, 0);
        assert_eq!(metric_report.drills[0].location, [10.0, 20.0]);
        assert_eq!(inch_report.declared_unit, Some(super::ExcellonUnits::Inch));
        assert_eq!(inch_report.unit_summary.supported_declarations, 1);
        assert_eq!(inch_report.unit_summary.metric_declarations, 0);
        assert_eq!(inch_report.unit_summary.inch_declarations, 1);
        assert_eq!(
            inch_report.drills[0].diameter,
            crate::scalar::scalar("0.254")
        );
        assert_eq!(
            inch_report.drills[0].location[0],
            crate::scalar::scalar("25.4")
        );
    }

    /// Keep unsupported unit evidence separate from the absence of a supported scale.
    #[test]
    fn unsupported_unit_declarations_are_reported_without_guessing_units() {
        let report = parse_excellon_report(
            r#"
            M48
            MILS
            T01C0.010
            %
            T01
            X001000Y002000
            M30
            "#,
            std::path::Path::new("unsupported-units.drl"),
        );

        assert!(report.declared_unit.is_none());
        assert_eq!(report.unit_summary.unsupported_declarations, 1);
        assert!(report.unit_summary.missing_unit_diagnostic);
        assert!(report.issues.iter().any(|issue| {
            matches!(
                issue.kind,
                ExcellonIssueKind::UnsupportedUnitDeclaration { .. }
            )
        }));
        assert!(
            report
                .issues
                .iter()
                .any(|issue| matches!(issue.kind, ExcellonIssueKind::MissingUnitDeclaration))
        );
        assert!(report.unit_summary.missing_unit_diagnostic);
    }

    /// Record a conflicting scale and retain the hit under the later declaration.
    #[test]
    fn reports_unit_conflict() {
        let report = parse_excellon_report(
            r#"
            METRIC,TZ
            T01C0.600
            INCH,TZ
            T01
            X001000Y002000
            "#,
            std::path::Path::new("test"),
        );

        assert!(
            report
                .issues
                .iter()
                .any(|issue| matches!(issue.kind, ExcellonIssueKind::UnitConflict { .. }))
        );
        assert_eq!(report.unit_summary.supported_declarations, 2);
        assert_eq!(report.unit_summary.metric_declarations, 1);
        assert_eq!(report.unit_summary.inch_declarations, 1);
        assert_eq!(report.unit_summary.conflicts, 1);
        assert_eq!(report.unit_summary.zero_suppression_declarations, 2);
        assert_eq!(report.drills.len(), 1);
    }

    /// Distinguish repeated values, replacements, zero tools and unknown machine codes.
    #[test]
    fn reports_tool_definition_conflicts() {
        let report = parse_excellon_report(
            r#"
            METRIC,TZ
            T01C0.600
            T01C0.600
            T01C0.900
            T02C0.000
            G99
            T01
            X010000Y020000
            "#,
            std::path::Path::new("test"),
        );

        let duplicate_count = report
            .issues
            .iter()
            .filter(|issue| {
                matches!(
                    issue.kind,
                    ExcellonIssueKind::DuplicateToolDefinition { .. }
                )
            })
            .count();
        let redefine_count = report
            .issues
            .iter()
            .filter(|issue| matches!(issue.kind, ExcellonIssueKind::ToolRedefinition { .. }))
            .count();

        assert_eq!(duplicate_count, 1);
        assert_eq!(redefine_count, 1);
        assert_eq!(report.drills.len(), 1);
        assert_eq!(report.tool_table.defined_tools, 2);
        assert_eq!(report.tool_table.duplicate_definitions, 1);
        assert_eq!(report.tool_table.redefinitions, 1);
        assert_eq!(report.tool_table.non_positive_definitions, 1);
        assert_eq!(report.tool_table.invalid_definitions, 1);
    }

    /// Reject alphabetic material in a coordinate and count one malformed hit.
    #[test]
    fn parse_rejects_non_numeric_coordinates_and_reports_issues() {
        let report = parse_excellon_report(
            r#"
            METRIC,TZ
            T01C0.600
            T01
            X01A000Y020000
            "#,
            std::path::Path::new("test"),
        );

        assert_eq!(report.drills.len(), 0);
        assert_eq!(report.hits.invalid_coordinate_records, 1);
        assert!(
            report
                .issues
                .iter()
                .any(|issue| matches!(issue.kind, ExcellonIssueKind::InvalidCoordinate { .. }))
        );
    }

    /// Count positioning, linear routing and slots independently of the following hit.
    #[test]
    fn routed_slot_commands_are_reported_without_creating_fake_drill_hits() {
        let report = parse_excellon_report(
            r#"
            M48
            METRIC,TZ
            T01C0.800
            %
            T01
            G00X010000Y010000
            G01X012000Y010000
            G85X014000Y010000X018000Y010000
            X020000Y020000
            M30
            "#,
            std::path::Path::new("slots.drl"),
        );

        assert_eq!(report.drills.len(), 1);
        assert_eq!(report.hits.parsed_hits, 1);
        assert_eq!(report.hits.active_tool_hits, 1);
        assert_eq!(report.hits.inline_tool_hits, 0);
        let route_commands = report
            .issues
            .iter()
            .filter_map(|issue| match &issue.kind {
                ExcellonIssueKind::RoutedSlotCommand { command } => Some(command.as_str()),
                _ => None,
            })
            .collect::<Vec<_>>();

        assert_eq!(route_commands, vec!["G00", "G01", "G85"]);
        assert_eq!(report.routing.commands, 3);
        assert_eq!(report.routing.rapid_moves, 1);
        assert_eq!(report.routing.linear_moves, 1);
        assert_eq!(report.routing.slot_commands, 1);
    }

    /// Balance inline and modal hit counts against rejected tools and coordinates.
    #[test]
    fn summarizes_inline_active_and_rejected_drill_hits() {
        let report = parse_excellon_report(
            r#"
            METRIC,TZ
            X001000Y001000
            T02X002000Y002000
            T03C0.000
            T03X003000Y003000
            T01C0.600
            T01X004000Y004000
            X005000Y005000
            X00600AY006000
            "#,
            std::path::Path::new("hits.drl"),
        );

        assert_eq!(report.drills.len(), 2);
        assert_eq!(report.hits.parsed_hits, 2);
        assert_eq!(report.hits.inline_tool_hits, 1);
        assert_eq!(report.hits.active_tool_hits, 1);
        assert_eq!(report.hits.hits_without_active_tool, 1);
        assert_eq!(report.hits.hits_with_unknown_tool, 1);
        assert_eq!(report.hits.hits_without_diameter, 1);
        assert_eq!(report.hits.invalid_coordinate_records, 1);
        assert_eq!(report.drill_summary.parsed_drills, 2);
        assert_eq!(report.drill_summary.unique_diameters, 1);
        assert_eq!(
            report.drill_summary.min_diameter,
            Some("0.6".parse::<Scalar>().unwrap())
        );
        assert_eq!(
            report.drill_summary.max_diameter,
            Some("0.6".parse::<Scalar>().unwrap())
        );
    }

    /// Check that positive, negative and missing plating hints reach drill summaries.
    #[test]
    fn filename_plating_intent_marks_sidecar_drills() {
        let text = r#"
            M48
            METRIC,TZ
            T01C0.600
            %
            T01
            X010000Y020000
            M30
            "#;
        let pth_report = parse_excellon_report(text, std::path::Path::new("board-PTH.drl"));
        let npth_report = parse_excellon_report(text, std::path::Path::new("board-NPTH.drl"));
        let unknown_report = parse_excellon_report(text, std::path::Path::new("board-drill.drl"));

        assert_eq!(
            infer_excellon_plating_intent(std::path::Path::new("board-PTH.drl")),
            Some(ExcellonPlatingIntent::Plated)
        );
        assert_eq!(
            infer_excellon_plating_intent(std::path::Path::new("board-NPTH.drl")),
            Some(ExcellonPlatingIntent::NonPlated)
        );
        assert!(pth_report.drills[0].plated);
        assert!(!npth_report.drills[0].plated);
        assert!(!unknown_report.drills[0].plated);
        assert_eq!(pth_report.drill_summary.parsed_drills, 1);
        assert_eq!(pth_report.drill_summary.plated_drills, 1);
        assert_eq!(pth_report.drill_summary.non_plated_drills, 0);
        assert_eq!(npth_report.drill_summary.parsed_drills, 1);
        assert_eq!(npth_report.drill_summary.plated_drills, 0);
        assert_eq!(npth_report.drill_summary.non_plated_drills, 1);
        assert_eq!(unknown_report.drill_summary.parsed_drills, 1);
        assert_eq!(unknown_report.drill_summary.unique_diameters, 1);
    }

    /// Count a repeated diameter only once while preserving all hits and both extrema.
    #[test]
    fn summarizes_drill_diameter_range_and_unique_diameters() {
        let report = parse_excellon_report(
            r#"
            M48
            METRIC
            T01C0.300
            T02C0.600
            %
            T01
            X010000Y020000
            X011000Y020000
            T02
            X012000Y020000
            M30
            "#,
            std::path::Path::new("board-PTH.drl"),
        );

        assert_eq!(report.drill_summary.parsed_drills, 3);
        assert_eq!(report.drill_summary.plated_drills, 3);
        assert_eq!(report.drill_summary.non_plated_drills, 0);
        assert_eq!(report.drill_summary.unique_diameters, 2);
        assert_eq!(
            report.drill_summary.min_diameter,
            Some("0.3".parse::<Scalar>().unwrap())
        );
        assert_eq!(
            report.drill_summary.max_diameter,
            Some("0.6".parse::<Scalar>().unwrap())
        );
    }

    /// Record an undefined selection separately from its later rejected hit.
    #[test]
    fn unknown_tool_selection_is_reported() {
        let report = parse_excellon_report(
            r#"
            METRIC,TZ
            T02
            X010000Y020000
            "#,
            std::path::Path::new("test"),
        );

        assert!(
            report
                .issues
                .iter()
                .any(|issue| matches!(issue.kind, ExcellonIssueKind::UnknownToolSelection { .. }))
        );
    }

    /// Expose missing unit evidence even when a tool was never selected.
    #[test]
    fn report_without_units_warns_when_geometry_is_present() {
        let report = parse_excellon_report(
            r#"
            T01C0.600
            X010000Y020000
            "#,
            std::path::Path::new("test"),
        );

        assert!(
            report
                .issues
                .iter()
                .any(|issue| matches!(issue.kind, ExcellonIssueKind::MissingUnitDeclaration))
        );
    }

    /// KiCad exports of the same two vias in both units and all four
    /// zero modes must agree in millimeters, including short fields.
    #[test]
    fn kicad_fixed_width_exports_match_decimal_geometry() {
        for (unit, grid, tool, mode, records) in [
            ("INCH", "-:-", "0.0200", "", "X0.01Y-0.05\nX0.1Y-0.5"),
            (
                "INCH",
                "2:4",
                "0.0200",
                "",
                "X000100Y-000500\nX001000Y-005000",
            ),
            ("INCH", "2:4", "0.0200", ",TZ", "X100Y-500\nX1000Y-5000"),
            ("INCH", "2:4", "0.0200", ",LZ", "X0001Y-0005\nX001Y-005"),
            ("METRIC", "-:-", "0.508", "", "X0.254Y-1.27\nX2.54Y-12.7"),
            (
                "METRIC",
                "3:3",
                "0.508",
                "",
                "X000254Y-001270\nX002540Y-012700",
            ),
            ("METRIC", "3:3", "0.508", ",TZ", "X254Y-1270\nX2540Y-12700"),
            (
                "METRIC",
                "3:3",
                "0.508",
                ",LZ",
                "X000254Y-00127\nX00254Y-0127",
            ),
        ] {
            let text = format!(
                "M48\n; FORMAT={{{grid}/ absolute / {} / test}}\nFMAT,2\n{unit}{mode}\nT1C{tool}\n%\nG90\nG05\nT1\n{records}\nM30\n",
                unit.to_ascii_lowercase()
            );
            let drills = parse_excellon(&text);
            assert_eq!(drills.len(), 2, "{text}");
            for (drill, xy) in drills.iter().zip([["0.254", "-1.27"], ["2.54", "-12.7"]]) {
                assert_eq!(drill.location, xy.map(crate::scalar::scalar), "{text}");
                assert_eq!(drill.diameter, crate::scalar::scalar("0.508"));
            }
        }
    }

    /// A change of positioning mode affects both inline and subsequent
    /// hits. Missing axes and incremental steps use the last exact point.
    #[test]
    fn positioning_modes_retain_the_exact_current_point() {
        let text =
            "METRIC\nT1C0.25\nT1X1.01Y2.02\nG91\nX0.001Y-0.002\nT1X-0.01\nG90\nY3.0\nX4.0Y5.0\n";
        let drills = parse_excellon(text);
        assert_eq!(drills.len(), 5);
        for (d, xy) in drills.iter().zip([
            ["1.01", "2.02"],
            ["1.011", "2.018"],
            ["1.001", "2.018"],
            ["1.001", "3"],
            ["4", "5"],
        ]) {
            assert_eq!(d.location, xy.map(crate::scalar::scalar));
        }
    }

    /// A malformed definition cannot select a previously defined tool or
    /// turn its coordinate suffix into a new hit.
    #[test]
    fn malformed_tool_definitions_are_not_selections() {
        let report = parse_excellon_report(
            "METRIC\nT1C0.5\nT2C0.8\nT1\nT2CbadX4Y5\nX6Y7\nT3Cbad\nX8Y9\n",
            std::path::Path::new("tools.drl"),
        );
        assert_eq!(report.tool_table.invalid_definitions, 2);
        assert_eq!(report.drills.len(), 2);
        assert!(
            report
                .drills
                .iter()
                .all(|d| d.diameter == crate::scalar::scalar("0.5"))
        );
        assert_eq!(report.issues.len(), 3);
        assert!(matches!(&report.issues[0].kind,
            ExcellonIssueKind::InvalidToolDefinition { tool, raw_diameter }
                if tool == "T2" && raw_diameter == "badX4Y5"));
        assert_eq!(report.issues[1].line, 6);
        assert!(matches!(
            report.issues[1].kind,
            ExcellonIssueKind::InferredCoordinateFormat
        ));
        assert!(matches!(&report.issues[2].kind,
            ExcellonIssueKind::InvalidToolDefinition { tool, raw_diameter }
                if tool == "T3" && raw_diameter == "bad"));
    }

    /// Reject invalid signs, unknown prefixes and dependent positions
    /// after a corrupt record. A fresh absolute pair restores the anchor.
    #[test]
    fn malformed_hits_cannot_supply_position_evidence() {
        for format in ["", ";FILE_FORMAT=3:3\n"] {
            let text = format!(
                "{format}METRIC\nT1C0.5\nT1\nX--1000Y2000\nX+-1000Y2000\nBADX1Y2\nT1junkX1Y2\nXbadY1\nG91\nX1Y1\nG90\nX1.0Y2.0\n"
            );
            let report = parse_excellon_report(&text, std::path::Path::new("bad.drl"));
            assert_eq!(report.hits.invalid_coordinate_records, 6, "{report:?}");
            assert_eq!(report.drills.len(), 1);
        }
    }

    /// Slot records can place G85 between two points. Neither the endpoints
    /// nor data after the end of the program are round drill hits.
    #[test]
    fn inline_slot_and_post_program_data_are_not_hits() {
        let report = parse_excellon_report(
            "METRIC\nT1C0.5\nT1\nX1Y2G85X3Y4\nG02X4Y5\nG05\nX6Y7\nM30\nX8Y9\n",
            std::path::Path::new("slot.drl"),
        );
        assert_eq!(report.routing.slot_commands, 1);
        assert_eq!(report.routing.commands, 2);
        assert_eq!(report.drills.len(), 1);
        assert_eq!(report.drills[0].location, [6.0, 7.0]);
    }

    /// Directory labels and substrings must not reverse filename evidence.
    #[test]
    fn plating_intent_uses_only_complete_basename_tokens() {
        let intent = |name: &str| infer_excellon_plating_intent(std::path::Path::new(name));
        assert_eq!(
            intent("NPTH/board-PTH.drl"),
            Some(ExcellonPlatingIntent::Plated)
        );
        assert_eq!(intent("PTH/board.drl"), None);
        assert_eq!(intent("xnon-platedsuffix.drl"), None);
        assert_eq!(
            intent("board-non plated.drl"),
            Some(ExcellonPlatingIntent::NonPlated)
        );
    }

    /// A late declaration cannot retroactively resolve earlier tool units.
    #[test]
    fn late_units_and_invalid_formats_remain_visible() {
        let report = parse_excellon_report(
            "T1C0.5\nMETRIC\nT1\n;FILE_FORMAT=2:4\n;FILE_FORMAT=2:3\nX100Y200\nX1.0Y2.0\n",
            std::path::Path::new("ambiguous.drl"),
        );
        assert!(report.unit_summary.missing_unit_diagnostic);
        assert_eq!(report.drills.len(), 1);
        assert!(report.issues.iter().any(|i| i.line == 5));
    }

    /// Warn once for the fallback grid, including a short integer, while
    /// explicit decimal values and zero never need a missing field width.
    #[test]
    fn only_ambiguous_coordinates_qualify_the_file() {
        let source = std::path::Path::new("grid.drl");
        let preamble = "METRIC,TZ\nT1C0.5\nT1\nX0Y0\nX1.0Y-2.5\n";
        assert!(!parse_excellon_report(preamble, source).has_incomplete_geometry());
        let report = parse_excellon_report(&format!("{preamble}X5Y0\nX1200Y10\n"), source);
        assert!(report.has_incomplete_geometry());
        assert_eq!(
            report
                .issues
                .iter()
                .filter(|i| matches!(i.kind, ExcellonIssueKind::InferredCoordinateFormat))
                .map(|i| i.line)
                .collect::<Vec<_>>(),
            [6]
        );
        assert_eq!(report.drills[2].location, [5.0, 0.0]);
        assert_eq!(report.drills[3].location[0], crate::scalar::scalar("1.2"));
    }

    /// A unit mask and numeric tool aliases survive feed and speed fields.
    /// Modal routes must not generate extra round holes with the cutter down.
    #[test]
    fn masked_positions_and_router_state() {
        let report = parse_excellon_report(
            "M48\nMETRIC,LZ,000.000\nT01C.5F100S40\nM95\nT1\nX0025Y004\nM15\nX003Y006\nM16\nG05\nX0001Y001\nT00\nX004Y000\n",
            std::path::Path::new("modals.drl"),
        );
        assert_eq!(report.program.header_end_line, Some(4));
        assert_eq!(report.hits.invalid_coordinate_records, 1);
        assert_eq!(report.hits.hits_without_active_tool, 1);
        assert_eq!(report.drills.len(), 2);
        assert_eq!(report.drills[0].diameter, crate::scalar::scalar("0.5"));
        assert_eq!(report.drills[0].location, [2.5, 4.0]);
        assert_eq!(report.drills[1].location[0], crate::scalar::scalar("0.1"));
        assert_eq!(
            report.drill_summary.coordinate_grid,
            SourceGridFacts::source_grid(SourceUnit::Excellon, 1000)
        );
    }

    /// Invalid widths and overlong fixed fields must leave later decimal
    /// pairs usable and avoid treating the offending integers as whole units.
    #[test]
    fn reject_unknown_and_overfull_fixed_grids() {
        for format in [
            ";FILE_FORMAT=2:3",
            ";FILE_FORMAT=0:4",
            ";FILE_FORMAT=?",
            ";FILE_FORMAT=1:2550",
        ] {
            let report = parse_excellon_report(
                &format!("{format}\nMETRIC\nT1C0.25\nT1\nX123456Y1\nX1.5Y1.75\n"),
                std::path::Path::new("format.drl"),
            );
            assert_eq!(report.hits.invalid_coordinate_records, 1);
            assert!(report.has_incomplete_geometry());
            assert_eq!(report.drills.len(), 1);
            assert_eq!(report.drills[0].location, [1.5, 1.75]);
        }
    }

    /// A four-byte character between axis markers used to expose a UTF-8
    /// slicing failure. Reject the whole record, invalidate the previous
    /// position and resume only at a complete absolute coordinate.
    #[test]
    fn saved_multibyte_coordinate_invalidates_modal_position() {
        let malformed = " X𐰀Y";
        let source = std::path::Path::new("fuzz.drl");
        let report = parse_excellon_report(malformed, source);
        assert!(report.drills.is_empty());
        assert_eq!(report.hits.invalid_coordinate_records, 1);
        assert!(report.issues.iter().any(|issue| {
            issue.line == 1
                && matches!(&issue.kind, ExcellonIssueKind::InvalidCoordinate {
                raw_line, ..
            } if raw_line == malformed.trim())
        }));

        let input = format!("METRIC\nT1C0.25\nT1\nX1.0Y2.0\n{malformed}\nY3.0\nX4.0Y5.0\n");
        let report = parse_excellon_report(&input, source);
        assert!(report.has_incomplete_geometry());
        assert_eq!(report.hits.invalid_coordinate_records, 2);
        assert_eq!(report.drills.len(), 2);
        assert_eq!(report.drills[0].location, [1.0, 2.0]);
        assert_eq!(report.drills[1].location, [4.0, 5.0]);
    }

    proptest! {
        /// Scan generated non-control text without unwinding.
        #[test]
        fn arbitrary_excellon_text_never_panics(input in "\\PC*") {
            let _ = parse_excellon_report(&input, std::path::Path::new("fuzz.drl"));
        }

        /// Check generated six-digit metric coordinates and positive diameters.
        #[test]
        fn generated_metric_hits_are_finite(x in 0u32..999_999, y in 0u32..999_999, diameter in 1u32..5000) {
            let text = format!(
                "METRIC,TZ\nT01C{}.{:03}\nT01\nX{x:06}Y{y:06}\n",
                diameter / 1000,
                diameter % 1000
            );
            let report = parse_excellon_report(&text, std::path::Path::new("fuzz.drl"));
            prop_assert_eq!(report.drills.len(), 1);
            prop_assert!(report.drills[0].location[0].is_finite());
            prop_assert!(report.drills[0].location[1].is_finite());
            prop_assert!(report.drills[0].diameter.is_finite());
            prop_assert!(crate::scalar::gt(&report.drills[0].diameter, &crate::Scalar::zero()));
        }
    }
}
