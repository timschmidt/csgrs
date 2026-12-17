//! Lightweight Gerber image setup, file, aperture, and object metadata extraction.
//!
//! The geometry loader already parses the image commands needed by design-rule
//! checks. This module extracts a deliberately narrow subset of X2/X3 metadata
//! so package-readiness checks can understand layer intent even when filenames
//! are opaque, image units can be preserved, and aperture, component, pin, and
//! net intent can become structured parser evidence.
//!
//! The [Ucamco Gerber specification, revision 2024.05](https://www.ucamco.com/files/downloads/file_en/456/gerber-layer-format-specification-revision-2024-05_en.pdf)
//! describes image commands and attributes in chapters 4 and 5. This projection
//! accepts some legacy forms, including `G04 #@!` attributes. It neither validates
//! the full grammar nor builds geometry. Missing diagnostics cannot certify a file.
//! The independent geometry loader may reject input accepted here.

mod declarations;
mod stream;
#[cfg(test)]
mod tests;

use crate::geometry::SourceGridFacts;
use crate::scalar::Scalar;
pub(crate) use declarations::{
    file_function_role_fields, normalized_token, valid_creation_date_value,
};

/// Gerber file units declared by the `%MO...*%` mode command.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum GerberUnits {
    /// Metric coordinates and aperture dimensions, expressed in millimeters.
    Millimeters,
    /// Imperial coordinates and aperture dimensions, expressed in inches.
    Inches,
}

/// Gerber fixed-coordinate format declared by the `%FS...*%` command.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct GerberCoordinateFormat {
    /// Number of integer digits in X/Y coordinate values.
    pub integer_digits: u8,
    /// Number of decimal digits in X/Y coordinate values.
    pub decimal_digits: u8,
}

/// Image setup commands that affect coordinate interpretation.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct GerberImageSetup {
    /// File units declared by `%MOMM*%` or `%MOIN*%`.
    pub units: Option<GerberUnits>,
    /// Coordinate digit format declared by `%FSLAX..Y..*%`.
    pub coordinate_format: Option<GerberCoordinateFormat>,
}

/// File-level Gerber attributes used by package-readiness checks.
///
/// The first supplied value wins even if it generates a warning. Fields are
/// trimmed individually and empty positions remain visible between commas.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct GerberLayerMetadata {
    /// Value of the X2 `.Part` file attribute, for example `Single`, `Array`,
    /// `FabricationPanel`, `Coupon`, or `Other,<field>`.
    pub part: Option<String>,
    /// Value of the X2 `.FileFunction` file attribute, for example
    /// `Copper,L1,Top`.
    pub file_function: Option<String>,
    /// Value of the X2 `.FilePolarity` file attribute, for example `Positive`
    /// or `Negative`.
    pub file_polarity: Option<String>,
    /// Optional identifier from the X2 `.SameCoordinates` file attribute.
    ///
    /// `Some("")` means the attribute was present without an identifier, which
    /// is valid in Gerber X2.
    pub same_coordinates: Option<String>,
    /// Value of the X2 `.CreationDate` file attribute.
    pub creation_date: Option<String>,
    /// Value of the X2 `.GenerationSoftware` file attribute, commonly
    /// `<vendor>,<application>,<version>`.
    pub generation_software: Option<String>,
    /// Value of the X2 `.ProjectId` file attribute, commonly
    /// `<name>,<guid>,<revision>`.
    pub project_id: Option<String>,
    /// Value of the X2 `.MD5` file attribute.
    pub md5: Option<String>,
}

/// Aperture-level Gerber attribute extracted for future design-intent checks.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberApertureMetadata {
    /// One-based source line number where the attribute was declared.
    pub line: usize,
    /// Field-trimmed `.AperFunction` value, for example `SMDPad,CuDef`.
    pub function: String,
}

/// Gerber aperture definition extracted from a `%ADD...*%` command.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberApertureDefinition {
    /// One-based source line number where the aperture was defined.
    pub line: usize,
    /// Aperture D-code. Gerber reserves D01-D09, so valid apertures start at D10.
    pub d_code: u32,
    /// Aperture template name such as `C`, `R`, `O`, `P`, or a macro name.
    pub template: String,
    /// Trimmed parameter text after the comma or compact standard-template separator.
    pub parameters: Option<String>,
}

/// Gerber aperture macro definition extracted from a `%AM...*%` command.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberApertureMacro {
    /// One-based source line number where the macro was declared.
    pub line: usize,
    /// Macro name used later as a custom `%ADD...*%` aperture template.
    pub name: String,
    /// Body without boundary whitespace and final stars, retaining internal line breaks.
    pub body: String,
    /// Number of primitive and variable-assignment statements, excluding comments.
    pub primitive_count: usize,
}

/// Gerber aperture usage extracted from image operation commands.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberApertureUse {
    /// One-based source line number where the aperture was selected or used.
    pub line: usize,
    /// Aperture D-code selected or used by the operation.
    pub d_code: u32,
    /// Whether this record is a `Dnn` selection or an operation using the current aperture.
    pub kind: GerberApertureUseKind,
}

/// How a Gerber aperture was used in the image stream.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum GerberApertureUseKind {
    /// Defined `Dnn*` selection, including legacy `G54Dnn*`.
    Select,
    /// `D01` stroke outside region mode using the current aperture.
    Draw,
    /// `D03` flash operation using the current aperture.
    Flash,
}

/// Coordinate operation extracted from an image statement ending in `D01`, `D02`, or `D03`.
///
/// Fields preserve signs and leading zeros. An omitted or empty field gives
/// `None`, even when a current point would determine the coordinate. An event
/// can survive a missing-aperture diagnostic.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberCoordinateOperation {
    /// One-based source line number where the operation appeared.
    pub line: usize,
    /// Operation kind declared by the trailing D-code.
    pub kind: GerberCoordinateOperationKind,
    /// Raw X coordinate field, still in the file's fixed coordinate notation.
    pub x: Option<String>,
    /// Raw Y coordinate field, still in the file's fixed coordinate notation.
    pub y: Option<String>,
    /// Raw I arc-offset field, still in the file's fixed coordinate notation.
    pub i: Option<String>,
    /// Raw J arc-offset field, still in the file's fixed coordinate notation.
    pub j: Option<String>,
    /// Source-grid facts inferred from the active Gerber coordinate format.
    ///
    /// This is advisory parser provenance, not a geometry decision. Gerber
    /// fixed-coordinate notation represents integer ticks on the `%FS...%`
    /// grid; retaining that denominator lets later exact predicates choose
    /// shared-denominator arithmetic without rediscovering the grid from
    /// rounded compatibility coordinates. Representation structure is
    /// preserved before scalar expansion.
    pub grid: SourceGridFacts,
}

/// Gerber coordinate operation kind.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum GerberCoordinateOperationKind {
    /// `D01` adds a contour segment inside a region and strokes elsewhere.
    Draw,
    /// `D02` moves the current point without exposure.
    Move,
    /// `D03` flashes the current aperture.
    Flash,
}

/// Gerber image polarity declared by `%LP...*%`.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum GerberImagePolarity {
    /// Dark polarity adds material to the image.
    Dark,
    /// Clear polarity subtracts material from the image.
    Clear,
}

/// Gerber image transformation extracted from `%LM...*%`, `%LR...*%`, or `%LS...*%`.
#[derive(Clone, Debug, PartialEq)]
pub struct GerberImageTransform {
    /// One-based source line number where the transformation was declared.
    pub line: usize,
    /// Individual change declared here, without composing earlier transforms.
    pub kind: GerberImageTransformKind,
}

/// Stateful Gerber image transformation command.
#[derive(Clone, Debug, PartialEq)]
pub enum GerberImageTransformKind {
    /// Mirror mode declared by `%LM...*%`.
    Mirror(
        /// Axes selected for reflection, including the reset mode.
        GerberMirrorMode,
    ),
    /// Rotation angle in degrees declared by `%LR...*%`.
    Rotation(
        /// Exact signed degrees as parsed, without angle reduction.
        Scalar,
    ),
    /// Scale factor declared by `%LS...*%`.
    Scale(
        /// Exact factor proved strictly positive.
        Scalar,
    ),
}

/// Gerber mirror mode declared by `%LM...*%`.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum GerberMirrorMode {
    /// No mirroring.
    None,
    /// Mirror the X axis.
    X,
    /// Mirror the Y axis.
    Y,
    /// Mirror both axes.
    XY,
}

/// Image polarity change extracted from a `%LP...*%` command.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberPolarityChange {
    /// One-based source line number where the polarity was declared.
    pub line: usize,
    /// Polarity state after this command.
    pub polarity: GerberImagePolarity,
}

/// Gerber region-mode transition extracted from `G36*` and `G37*` commands.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberRegionEvent {
    /// One-based source line number where the transition was declared.
    pub line: usize,
    /// Region-mode transition kind.
    pub kind: GerberRegionEventKind,
}

/// State transition for Gerber region mode.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum GerberRegionEventKind {
    /// `G36*` starts a region outline.
    Start,
    /// `G37*` ends the current region outline.
    End,
}

/// Gerber step-and-repeat transition extracted from `%SR...*%` commands.
#[derive(Clone, Debug, PartialEq)]
pub struct GerberStepRepeatEvent {
    /// One-based source line number where the transition was declared.
    pub line: usize,
    /// Step-and-repeat transition kind.
    pub kind: GerberStepRepeatEventKind,
}

/// State transition for Gerber step-and-repeat mode.
#[derive(Clone, Debug, PartialEq)]
pub enum GerberStepRepeatEventKind {
    /// `%SRX...Y...I...J...*%` starts repeated plotting.
    Start {
        /// Number of repeated copies in the X direction.
        x_repeats: u32,
        /// Number of repeated copies in the Y direction.
        y_repeats: u32,
        /// X-axis step distance in the file's current unit system.
        x_step: Scalar,
        /// Y-axis step distance in the file's current unit system.
        y_step: Scalar,
    },
    /// `%SR*%` ends the current step-and-repeat block.
    End,
}

/// Gerber interpolation mode declared by `G01`, `G02`, or `G03`.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum GerberInterpolationMode {
    /// Linear interpolation for straight draws.
    Linear,
    /// Clockwise circular interpolation for arc draws.
    ClockwiseCircular,
    /// Counter-clockwise circular interpolation for arc draws.
    CounterClockwiseCircular,
}

/// Interpolation mode declaration extracted from the image stream.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberInterpolationEvent {
    /// One-based source line number where the mode was declared.
    pub line: usize,
    /// Active interpolation mode after this declaration.
    pub mode: GerberInterpolationMode,
}

/// Gerber arc quadrant mode declared by `G74` or `G75`.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum GerberQuadrantMode {
    /// Single-quadrant arc interpolation.
    Single,
    /// Multi-quadrant arc interpolation.
    Multi,
}

/// Quadrant mode declaration extracted from the image stream.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberQuadrantEvent {
    /// One-based source line number where the mode was declared.
    pub line: usize,
    /// Active quadrant mode after this declaration.
    pub mode: GerberQuadrantMode,
}

/// Object-level Gerber attribute extracted for future netlist and assembly checks.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GerberObjectMetadata {
    /// X2/X3 `.N` object attribute naming the CAD net or nets for a conducting object.
    Net {
        /// One-based source line number where the attribute was declared.
        line: usize,
        /// Net names. A single empty string is the standard unconnected-object marker.
        nets: Vec<String>,
    },
    /// X2/X3 `.C` object attribute naming the component reference designator.
    Component {
        /// One-based source line number where the attribute was declared.
        line: usize,
        /// Component reference designator.
        refdes: String,
    },
    /// X2/X3 `.P` object attribute naming a component pin.
    Pin {
        /// One-based source line number where the attribute was declared.
        line: usize,
        /// Component reference designator.
        refdes: String,
        /// Pin number. `None` means the attribute used the standard empty pin field.
        pin: Option<String>,
    },
}

/// Gerber attribute-delete command extracted from `%TD...*%`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberAttributeDelete {
    /// One-based source line number where the delete command appeared.
    pub line: usize,
    /// Attribute delete target.
    pub target: GerberAttributeDeleteTarget,
}

/// Target of a Gerber `%TD...*%` attribute-delete command.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GerberAttributeDeleteTarget {
    /// `%TD*%` clears all currently active aperture/object attributes.
    All,
    /// `%TD.<name>*%` clears the named active aperture/object attribute.
    Named(
        /// Trimmed target including its leading dot.
        String,
    ),
}

/// Gerber metadata extraction report with non-fatal parser diagnostics.
///
/// Each event vector preserves source order within its category. Equal line
/// numbers cannot establish order across categories. Deletions are recorded
/// without erasing prior declarations or binding them to geometry. Repeats
/// are recorded once without expanding the repeated operations.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GerberMetadataReport {
    /// Parsed image setup commands used to interpret coordinates.
    pub image_setup: GerberImageSetup,
    /// Parsed file-level attributes.
    pub metadata: GerberLayerMetadata,
    /// Parsed aperture-level `.AperFunction` declarations.
    pub aperture_functions: Vec<GerberApertureMetadata>,
    /// Parsed aperture definitions from `%ADD...*%` commands.
    pub aperture_definitions: Vec<GerberApertureDefinition>,
    /// Parsed aperture macro definitions from `%AM...*%` commands.
    pub aperture_macros: Vec<GerberApertureMacro>,
    /// Successful selections, strokes and flashes with a known aperture.
    pub aperture_uses: Vec<GerberApertureUse>,
    /// Parsed coordinate operations ending in `D01`, `D02`, or `D03`.
    pub coordinate_operations: Vec<GerberCoordinateOperation>,
    /// Parsed image polarity changes from `%LP...*%` commands.
    pub polarity_changes: Vec<GerberPolarityChange>,
    /// Parsed image transformations from `%LM...*%`, `%LR...*%`, and `%LS...*%`.
    pub image_transforms: Vec<GerberImageTransform>,
    /// Parsed region-mode transitions from `G36*` and `G37*` commands.
    pub region_events: Vec<GerberRegionEvent>,
    /// Parsed step-and-repeat transitions from `%SR...*%` commands.
    pub step_repeat_events: Vec<GerberStepRepeatEvent>,
    /// Parsed interpolation mode declarations from `G01`, `G02`, and `G03`.
    pub interpolation_events: Vec<GerberInterpolationEvent>,
    /// Parsed quadrant mode declarations from `G74` and `G75`.
    pub quadrant_events: Vec<GerberQuadrantEvent>,
    /// Parsed object-level `.N`, `.C`, and `.P` declarations.
    pub object_attributes: Vec<GerberObjectMetadata>,
    /// Parsed attribute-delete commands from `%TD...*%`.
    pub attribute_deletes: Vec<GerberAttributeDelete>,
    /// Non-fatal issues found while reading file-level attributes.
    pub issues: Vec<GerberMetadataIssue>,
}

/// Non-fatal Gerber metadata parser issue.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GerberMetadataIssue {
    /// One-based source line number.
    pub line: usize,
    /// Machine-readable issue kind.
    pub kind: GerberMetadataIssueKind,
}

/// Public enumeration for `GerberMetadataIssueKind`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GerberMetadataIssueKind {
    /// A file attribute that requires a value was present without one.
    MissingFileAttributeValue {
        /// Attribute name, for example `TF.FileFunction`.
        attribute: String,
    },
    /// A file attribute was repeated with the same value.
    DuplicateFileAttribute {
        /// Attribute name, for example `TF.FilePolarity`.
        attribute: String,
        /// Repeated attribute value.
        value: String,
    },
    /// A file attribute was repeated with a different value.
    ConflictingFileAttribute {
        /// Attribute name, for example `TF.FileFunction`.
        attribute: String,
        /// First value kept by the parser.
        first: String,
        /// Later conflicting value.
        duplicate: String,
    },
    /// A file attribute used a value outside the standard value set.
    InvalidFileAttributeValue {
        /// Attribute name, for example `TF.FilePolarity`.
        attribute: String,
        /// Attribute value kept by the parser for downstream review.
        value: String,
    },
    /// An aperture attribute that requires a value was present without one.
    MissingApertureAttributeValue {
        /// Attribute name, for example `TA.AperFunction`.
        attribute: String,
    },
    /// An aperture attribute used a value outside the standard form HyperDRC validates.
    InvalidApertureAttributeValue {
        /// Attribute name, for example `TA.AperFunction`.
        attribute: String,
        /// Attribute value kept by the parser for downstream review.
        value: String,
    },
    /// An aperture definition was present without a D-code or template.
    MissingApertureDefinitionValue {
        /// Command name, currently `ADD`.
        command: String,
    },
    /// An aperture definition used a malformed D-code, template, or parameter list.
    InvalidApertureDefinitionValue {
        /// Command name, currently `ADD`.
        command: String,
        /// Command value kept by the parser for downstream review.
        value: String,
    },
    /// An aperture D-code was repeated with the same definition.
    DuplicateApertureDefinition {
        /// Aperture D-code.
        d_code: u32,
    },
    /// An aperture D-code was repeated with a different definition.
    ConflictingApertureDefinition {
        /// Aperture D-code.
        d_code: u32,
        /// First definition kept by the parser.
        first: String,
        /// Later conflicting definition.
        duplicate: String,
    },
    /// An aperture macro was present without a name or body.
    MissingApertureMacroValue {
        /// Command name, currently `AM`.
        command: String,
    },
    /// A macro was truncated or failed name, statement or body checks.
    InvalidApertureMacroValue {
        /// Command name, currently `AM`.
        command: String,
        /// Command value kept by the parser for downstream review.
        value: String,
    },
    /// An aperture macro name was repeated with the same body.
    DuplicateApertureMacro {
        /// Macro name.
        name: String,
    },
    /// An aperture macro name was repeated with a different body.
    ConflictingApertureMacro {
        /// Macro name.
        name: String,
        /// First macro body summary kept by the parser.
        first: String,
        /// Later conflicting macro body summary.
        duplicate: String,
    },
    /// A `Dnn` command selected an aperture that has not been defined.
    UndefinedApertureSelection {
        /// Undefined aperture D-code.
        d_code: u32,
    },
    /// A stroke or flash lacked a valid selection, possibly after an undefined D-code.
    MissingCurrentAperture {
        /// Operation code, usually `D01` or `D03`.
        operation: String,
    },
    /// An image polarity command that requires a value was present without one.
    MissingPolarityCommandValue {
        /// Command name, currently `LP`.
        command: String,
    },
    /// An image polarity command used a malformed polarity value.
    InvalidPolarityCommandValue {
        /// Command name, currently `LP`.
        command: String,
        /// Command value kept by the parser for downstream review.
        value: String,
    },
    /// A `G36*` region start appeared while a region was already open.
    NestedRegion {
        /// One-based line where the already-open region started.
        open_line: usize,
    },
    /// A `G37*` region end appeared while no region was open.
    UnmatchedRegionEnd,
    /// End of file was reached while a `G36*` region was still open.
    UnterminatedRegion {
        /// One-based line where the unterminated region started.
        open_line: usize,
    },
    /// A step-and-repeat command used malformed or incomplete parameters.
    InvalidStepRepeatCommandValue {
        /// Command name, currently `SR`.
        command: String,
        /// Command value kept by the parser for downstream review.
        value: String,
    },
    /// A step-and-repeat start appeared while another repeat block was already open.
    NestedStepRepeat {
        /// One-based line where the already-open repeat block started.
        open_line: usize,
    },
    /// A step-and-repeat close appeared while no repeat block was open.
    UnmatchedStepRepeatEnd,
    /// End of file was reached while a step-and-repeat block was still open.
    UnterminatedStepRepeat {
        /// One-based line where the unterminated repeat block started.
        open_line: usize,
    },
    /// An object attribute that requires a value was present without one.
    MissingObjectAttributeValue {
        /// Attribute name, for example `TO.C`.
        attribute: String,
    },
    /// An object attribute used a value outside the standard form HyperDRC validates.
    InvalidObjectAttributeValue {
        /// Attribute name, for example `TO.P`.
        attribute: String,
        /// Attribute value kept by the parser for downstream review.
        value: String,
    },
    /// An attribute-delete command used a malformed target.
    InvalidAttributeDeleteValue {
        /// Command name, currently `TD`.
        command: String,
        /// Command value kept by the parser for downstream review.
        value: String,
    },
    /// An image setup command that requires a value was present without one.
    MissingImageCommandValue {
        /// Command name, for example `MO` or `FS`.
        command: String,
    },
    /// An image setup command used a value outside the standard form HyperDRC validates.
    InvalidImageCommandValue {
        /// Command name, for example `MO` or `FS`.
        command: String,
        /// Command value kept by the parser for downstream review.
        value: String,
    },
    /// An image setup command was repeated with the same value.
    DuplicateImageCommand {
        /// Command name, for example `MO` or `FS`.
        command: String,
        /// Repeated command value.
        value: String,
    },
    /// An image setup command was repeated with a different value.
    ConflictingImageCommand {
        /// Command name, for example `MO` or `FS`.
        command: String,
        /// First value kept by the parser.
        first: String,
        /// Later conflicting value.
        duplicate: String,
    },
}

impl GerberMetadataIssue {
    /// Describe the issue for a warning. The caller attaches the file and source line.
    pub fn message(&self) -> String {
        match &self.kind {
            GerberMetadataIssueKind::MissingFileAttributeValue { attribute } => {
                format!("Gerber X2 file attribute {attribute} is missing its required value")
            }
            GerberMetadataIssueKind::DuplicateFileAttribute { attribute, value } => {
                format!("Gerber X2 file attribute {attribute} is repeated with value {value:?}")
            }
            GerberMetadataIssueKind::ConflictingFileAttribute {
                attribute,
                first,
                duplicate,
            } => format!(
                "Gerber X2 file attribute {attribute} is redefined from {first:?} to {duplicate:?}; the first value is used"
            ),
            GerberMetadataIssueKind::InvalidFileAttributeValue { attribute, value } => {
                format!("Gerber X2 file attribute {attribute} has non-standard value {value:?}")
            }
            GerberMetadataIssueKind::MissingApertureAttributeValue { attribute } => {
                format!("Gerber X2 aperture attribute {attribute} is missing its required value")
            }
            GerberMetadataIssueKind::InvalidApertureAttributeValue { attribute, value } => {
                format!("Gerber X2 aperture attribute {attribute} has non-standard value {value:?}")
            }
            GerberMetadataIssueKind::MissingApertureDefinitionValue { command } => {
                format!(
                    "Gerber aperture definition command {command} is missing its required value"
                )
            }
            GerberMetadataIssueKind::InvalidApertureDefinitionValue { command, value } => {
                format!(
                    "Gerber aperture definition command {command} has non-standard value {value:?}"
                )
            }
            GerberMetadataIssueKind::DuplicateApertureDefinition { d_code } => {
                format!("Gerber aperture definition D{d_code} is repeated with the same template")
            }
            GerberMetadataIssueKind::ConflictingApertureDefinition {
                d_code,
                first,
                duplicate,
            } => format!(
                "Gerber aperture definition D{d_code} is redefined from {first:?} to {duplicate:?}; the first definition is used"
            ),
            GerberMetadataIssueKind::MissingApertureMacroValue { command } => {
                format!("Gerber aperture macro command {command} is missing its required value")
            }
            GerberMetadataIssueKind::InvalidApertureMacroValue { command, value } => {
                format!("Gerber aperture macro command {command} has non-standard value {value:?}")
            }
            GerberMetadataIssueKind::DuplicateApertureMacro { name } => {
                format!("Gerber aperture macro {name} is repeated with the same body")
            }
            GerberMetadataIssueKind::ConflictingApertureMacro {
                name,
                first,
                duplicate,
            } => format!(
                "Gerber aperture macro {name} is redefined from {first:?} to {duplicate:?}; the first definition is used"
            ),
            GerberMetadataIssueKind::UndefinedApertureSelection { d_code } => {
                format!("Gerber image selects undefined aperture D{d_code}")
            }
            GerberMetadataIssueKind::MissingCurrentAperture { operation } => {
                format!("Gerber image operation {operation} requires a current aperture")
            }
            GerberMetadataIssueKind::MissingPolarityCommandValue { command } => {
                format!("Gerber image polarity command {command} is missing its required value")
            }
            GerberMetadataIssueKind::InvalidPolarityCommandValue { command, value } => {
                format!("Gerber image polarity command {command} has non-standard value {value:?}")
            }
            GerberMetadataIssueKind::NestedRegion { open_line } => {
                format!(
                    "Gerber region starts while the region opened on line {open_line} is still active"
                )
            }
            GerberMetadataIssueKind::UnmatchedRegionEnd => {
                "Gerber region end appears without an active region".to_string()
            }
            GerberMetadataIssueKind::UnterminatedRegion { open_line } => {
                format!("Gerber region opened on line {open_line} is not closed before end of file")
            }
            GerberMetadataIssueKind::InvalidStepRepeatCommandValue { command, value } => {
                format!("Gerber step-and-repeat command {command} has non-standard value {value:?}")
            }
            GerberMetadataIssueKind::NestedStepRepeat { open_line } => {
                format!(
                    "Gerber step-and-repeat starts while the repeat block opened on line {open_line} is still active"
                )
            }
            GerberMetadataIssueKind::UnmatchedStepRepeatEnd => {
                "Gerber step-and-repeat end appears without an active repeat block".to_string()
            }
            GerberMetadataIssueKind::UnterminatedStepRepeat { open_line } => {
                format!(
                    "Gerber step-and-repeat block opened on line {open_line} is not closed before end of file"
                )
            }
            GerberMetadataIssueKind::MissingObjectAttributeValue { attribute } => {
                format!("Gerber X2 object attribute {attribute} is missing its required value")
            }
            GerberMetadataIssueKind::InvalidObjectAttributeValue { attribute, value } => {
                format!("Gerber X2 object attribute {attribute} has non-standard value {value:?}")
            }
            GerberMetadataIssueKind::InvalidAttributeDeleteValue { command, value } => {
                format!(
                    "Gerber X2 attribute-delete command {command} has non-standard value {value:?}"
                )
            }
            GerberMetadataIssueKind::MissingImageCommandValue { command } => {
                format!("Gerber image command {command} is missing its required value")
            }
            GerberMetadataIssueKind::InvalidImageCommandValue { command, value } => {
                format!("Gerber image command {command} has non-standard value {value:?}")
            }
            GerberMetadataIssueKind::DuplicateImageCommand { command, value } => {
                format!("Gerber image command {command} is repeated with value {value:?}")
            }
            GerberMetadataIssueKind::ConflictingImageCommand {
                command,
                first,
                duplicate,
            } => format!(
                "Gerber image command {command} is redefined from {first:?} to {duplicate:?}; the first value is used"
            ),
        }
    }
}

/// Extract the X2 file-level metadata that HyperDRC currently consumes.
///
/// This computes a full [report](parse_gerber_metadata_report) and discards
/// its issues and event history. Use the report to distinguish invalid values
/// from clean declarations. A missing required value leaves its slot available.
///
/// ```
/// use hyperdrc::gerber_metadata::parse_gerber_metadata;
///
/// let metadata = parse_gerber_metadata(
///     b"%TF.Part,Single*%\n%TF.FileFunction,Copper,L1,Top*%\n%TF.FilePolarity,Positive*%\n%TF.SameCoordinates,PX1*%\n%TF.CreationDate,2026-05-16T12:00:00Z*%\n%TF.ProjectId,Widget,550e8400-e29b-41d4-a716-446655440000,A*%\n%TF.MD5,d41d8cd98f00b204e9800998ecf8427e*%",
/// );
/// assert_eq!(metadata.part.as_deref(), Some("Single"));
/// assert_eq!(metadata.file_function.as_deref(), Some("Copper,L1,Top"));
/// assert_eq!(metadata.file_polarity.as_deref(), Some("Positive"));
/// assert_eq!(metadata.same_coordinates.as_deref(), Some("PX1"));
/// assert_eq!(metadata.creation_date.as_deref(), Some("2026-05-16T12:00:00Z"));
/// assert_eq!(
///     metadata.project_id.as_deref(),
///     Some("Widget,550e8400-e29b-41d4-a716-446655440000,A")
/// );
/// assert_eq!(
///     metadata.md5.as_deref(),
///     Some("d41d8cd98f00b204e9800998ecf8427e")
/// );
/// ```
pub fn parse_gerber_metadata(bytes: &[u8]) -> GerberLayerMetadata {
    parse_gerber_metadata_report(bytes).metadata
}

/// Extract Gerber setup, X2/X3 attributes and image events through `M02*` or EOF.
///
/// Invalid UTF-8 is replaced lossily. Unknown commands are generally ignored.
/// A declaration affects subsequent commands, including those on the same
/// line. Diagnostics retain one-based source lines. Unclosed regions and
/// repeats point to the opening line. A failed aperture selection clears the
/// current aperture until a defined D-code is selected.
///
/// Storage grows with retained text and events. Lookups scan prior definitions,
/// so many different apertures or macros can cost quadratic time. There is
/// no parser-local resource limit.
///
/// ```
/// use hyperdrc::gerber_metadata::parse_gerber_metadata_report;
///
/// let report = parse_gerber_metadata_report(b"G36*X0Y0D02*X1Y0D01*X0Y1D01*X0Y0D01*G37*M02*");
/// assert!(report.issues.is_empty());
/// assert!(report.aperture_uses.is_empty());
/// assert_eq!(report.coordinate_operations.len(), 4);
/// ```
pub fn parse_gerber_metadata_report(bytes: &[u8]) -> GerberMetadataReport {
    let text = String::from_utf8_lossy(bytes);
    let mut report = GerberMetadataReport::default();
    stream::scan(&text, &mut report);

    log::trace!(
        "gerber metadata parse: units={} coordinate_format={} part={} file_function={} file_polarity={} same_coordinates={} creation_date={} generation_software={} project_id={} md5={} aper_functions={} aperture_definitions={} aperture_macros={} aperture_uses={} coordinate_operations={} polarity_changes={} image_transforms={} region_events={} step_repeat_events={} interpolation_events={} quadrant_events={} object_attributes={} attribute_deletes={} issues={}",
        report.image_setup.units.is_some(),
        report.image_setup.coordinate_format.is_some(),
        report.metadata.part.is_some(),
        report.metadata.file_function.is_some(),
        report.metadata.file_polarity.is_some(),
        report.metadata.same_coordinates.is_some(),
        report.metadata.creation_date.is_some(),
        report.metadata.generation_software.is_some(),
        report.metadata.project_id.is_some(),
        report.metadata.md5.is_some(),
        report.aperture_functions.len(),
        report.aperture_definitions.len(),
        report.aperture_macros.len(),
        report.aperture_uses.len(),
        report.coordinate_operations.len(),
        report.polarity_changes.len(),
        report.image_transforms.len(),
        report.region_events.len(),
        report.step_repeat_events.len(),
        report.interpolation_events.len(),
        report.quadrant_events.len(),
        report.object_attributes.len(),
        report.attribute_deletes.len(),
        report.issues.len()
    );

    report
}
