//! Gerber (RS-274X) input and output for native 2D curve geometry.
//!
//! The implementation uses `gerber-types` for code generation and `gerber_parser`
//! for parsing. Region contours and supported aperture exposures become filled
//! Hypercurve regions. Both stroke channels stay empty. The reader resolves
//! modal positions and sweep classes on the parsed grid. Straight rings and
//! flash centers keep decimal transforms. Curved rings and nonzero strokes
//! use binary64 positions. Predicate
//! certification concerns the constructed regions. It cannot establish
//! fidelity to analytic artwork or preservation through export quantization.

use crate::curve;
use crate::{GeometryContext, GeometryOutcome, context::GeometryDecisions};
use gerber_types::{
    Aperture, ApertureDefinition, AxisSelect, Circle, Command, CommentContent,
    CoordinateFormat, CoordinateMode, CoordinateNumber, Coordinates, DCode, ExtendedCode,
    FunctionCode, GCode, GerberCode, ImageMirroring, ImageOffset, ImagePolarity,
    ImageRotation, ImageScaling, InterpolationMode, MCode, Mirroring, Operation, Polarity,
    Rotation, Scaling, StepAndRepeat, Unit, ZeroOmission,
};
use hypercurve::{
    Contour2, CurveRegion2, CurveString2, FillRule, FiniteProjectionOptions,
    FiniteRegionProfile2,
};
use hyperlattice::Real;
use std::collections::HashMap;
use std::convert::TryFrom;
use std::fmt::Debug;
use std::io::{BufReader, Cursor};
use std::panic::{AssertUnwindSafe, catch_unwind};

use super::IoError;

mod records;

/// Local XY record used for file coordinates, finite sampling and serialization.
/// The generic container does not enforce finiteness; consumers validate values
/// before native promotion. It carries no independent topology or source evidence.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Coord<T> {
    /// Horizontal component in the consumer's current coordinate frame/units.
    x: T,
    /// Vertical component in the consumer's current coordinate frame/units.
    y: T,
}

/// Promotes a finite binary64 value exactly, erasing conversion failure to `None`.
fn real(value: f64) -> Option<Real> {
    Real::try_from(value).ok()
}

/// Requires finite binary64 promotion with a field-specific boundary error.
/// Does not recover pre-rounding source coordinates or an analytic sampling formula.
fn required_real(value: f64, field: &'static str) -> Result<Real, IoError> {
    real(value).ok_or(IoError::UnrepresentableCoordinate {
        format: "Gerber",
        field,
        target: "Real",
    })
}

/// Reject overflow and underflow to zero at a binary64 scaling boundary.
/// An explicit zero operand may yield zero. Surviving products can round.
fn scaled_value(value: f64, scale: f64, field: &'static str) -> Result<f64, IoError> {
    let product = value * scale;
    if !product.is_finite() || (product == 0.0 && value != 0.0 && scale != 0.0) {
        return Err(IoError::UnrepresentableCoordinate {
            format: "Gerber",
            field,
            target: "f64",
        });
    }
    Ok(product)
}

/// Requires a finite strictly positive boundary dimension, reporting malformed input otherwise.
fn positive(value: f64, field: &'static str) -> Result<f64, IoError> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(IoError::MalformedInput(format!(
            "Gerber {field} must be finite and positive"
        )))
    }
}

/// Evaluates one binary64 trigonometric circle sample at a radian angle.
/// No finite/radius validation or rounding-error bound is established here.
fn coord_on_circle(center: Coord<f64>, radius: f64, angle: f64) -> Coord<f64> {
    Coord {
        x: center.x + angle.cos() * radius,
        y: center.y + angle.sin() * radius,
    }
}

/// Samples the origin-centered circle in binary64 using the supplied radian angle.
fn origin_circle_coord(radius: f64, angle: f64) -> Coord<f64> {
    coord_on_circle(Coord { x: 0.0, y: 0.0 }, radius, angle)
}

/// Options used when exporting a native filled region to Gerber.
#[derive(Clone, Copy, Debug)]
pub struct GerberExportOptions {
    /// Gerber file units; native coordinates are treated as millimeters and
    /// divided by 25.4 for inch output. Defaults to millimeters.
    pub unit: Unit,
    /// Coordinate encoding for emitted X/Y values; only absolute mode is supported.
    /// Use 1–6 integer and 0–6 fractional digits. Defaults to
    /// leading-zero omission with four integer and six fractional digits.
    pub coordinate_format: CoordinateFormat,
}

impl Default for GerberExportOptions {
    /// Selects millimeters, absolute coordinates and leading-zero-omitted 4.6 encoding.
    fn default() -> Self {
        Self {
            unit: Unit::Millimeters,
            coordinate_format: CoordinateFormat::new(
                ZeroOmission::Leading,
                CoordinateMode::Absolute,
                4,
                6,
            ),
        }
    }
}

/// Distinct native filled, string, and path carriers imported from Gerber.
/// The current adapter populates only the filled region; both vector channels
/// are empty, including for traces whose aperture exposure is filled material.
pub type GerberImport = (CurveRegion2, Vec<CurveString2>, Vec<hypercurve::CurvePath2>);

/// Parses Gerber into distinct native filled, string, and path carriers.
/// Uses strict decisions through [`import_gerber_with_context`] and consumes its
/// separate outcome. See that function for finite construction and subset limits.
pub fn import_gerber(data: &[u8]) -> Result<GerberImport, IoError> {
    import_gerber_with_context(data, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Parses Gerber with the selected policy through region construction and composition.
///
/// Declare units once with `%MOMM*%` or `%MOIN*%` before any aperture
/// definition, image offset, repeat pitch or operation. Define each aperture
/// before selecting it, even if no exposure follows. Aperture numbers run
/// from 10 through 2,147,483,647. Leading zeros do not distinguish tools.
/// Declare each macro once before referencing it in an aperture definition.
/// Macro names are case-sensitive and use up to 127 ASCII letters, digits,
/// dots, underscores or dollar signs. The first character cannot be a digit.
/// The standard names C, R, O and P are reserved. The dependency resolves
/// only multi-character custom names. Macro bodies are never evaluated.
/// The parser must accept the entire document through the final M02 command.
///
/// Standard apertures are checked at definition, even if unused. A nonzero
/// length or rotation that rounds to zero during parsing returns
/// [`IoError::GerberParsing`] with the original line. Other rounding,
/// including to nonzero subnormal values, is possible. Parsed
/// binary64 lengths must be finite and nonnegative. Exposure requires
/// positive scaled dimensions. Polygons need at least three vertices and a
/// finite rotation. A circular hole must be positive and strictly inside the
/// aperture. A polygon of circumdiameter D and n sides admits a hole of
/// diameter less than D cos(π/n). Invalid dimensions return
/// [`IoError::MalformedInput`]. Flash construction rechecks clearance after
/// binary64 unit conversion and aperture scaling. Lost clearance returns
/// [`IoError::UnrepresentableCoordinate`]. For ordinary flashes, native
/// construction uses the original decimal lengths and LS factor and
/// requires positive clearance again. If the largest scaled dimension is
/// subnormal, the entire flash uses the parsed binary64 dimensions in
/// a local power-of-two frame. Both paths halve dimensions exactly before
/// placement. Aperture rotations can still introduce binary64 rounding.
///
///
/// The fixed-point format must give matching X and Y widths of one to six
/// integer digits and zero to six fractional digits. Leading and trailing
/// omission and absolute and incremental motion are supported. Supplied
/// fields appear once in XYIJ order. A sign does not count toward the width.
/// Only circular draws take I/J and at least one offset must be supplied.
/// A center-only draw keeps the current endpoint. Commands can share a
/// line. Only aperture macros may span lines. Declaration order, field and framing errors
/// return [`IoError::GerberParsing`] with the original line. Dependency
/// diagnostics can refer to normalized command lines. Packed commands,
/// center-only draws and explicit plus signs can require a copy of the
/// input. Preflight also stores one key per defined aperture and one
/// borrowed name per macro. It retains references to aperture parameters
/// and to LS, OF, SF and opening SR records in command order.
/// Buffer growth failures return [`IoError::Construction`].
///
/// The modal pen uses integer tenths of a nanometer, preserving both
/// millimeter and inch inputs at the parser's millionth-unit precision.
/// Flash centers and straight region rings use decimal image scale and
/// offset on this grid. Nonzero strokes and any ring containing an arc
/// use projected binary64 positions throughout. Even native commands must
/// pass projection checks. Nonfinite image points, nonzero products lost
/// to zero and merged linear endpoints return
/// [`IoError::UnrepresentableCoordinate`]. Other rounding remains possible.
///
/// Circular commands use source endpoint identity and strict orientation to
/// distinguish minor, half, major and full turns. Image quarter turns permute
/// signed axes. Interpolation fails with [`IoError::UnrepresentableCoordinate`]
/// if distinct endpoints merge, a radius collapses, a minor or major sweep
/// loses its class, or a sampled region arc or stroke boundary is collinear.
/// The projected radius check allows 32 binary64 epsilons times the larger
/// radius in millimeters, with a minimum scale of one. It does not prove
/// equal source radii. These checks do not certify topology preservation.
///
/// Circular flashes use 64-sided sampled polygons; obround flashes use sixteen
/// chords per quarter corner. Region arcs retain the transformed command
/// endpoints and sample the interior at equal angular steps (at least 32 chords,
/// nominally at most π/24 radians each). The next command starts at the
/// resolved endpoint. Circular strokes sample the aperture sweep separately.
/// Certification covers native decisions on these constructed polygons.
/// It gives no analytic error bound or complete source fidelity receipt.
///
/// Supports region contours with EvenOdd fill, standard flashes, straight
/// standard-aperture strokes, circular-aperture arc strokes, polarity and
/// step-repeat. An SR block must be balanced and cannot nest. Supply
/// positive u32 X and Y counts and unsigned decimal I and J pitches in
/// file units. Each completed exposure is copied in X-major/Y-minor order
/// before the next exposure. Multiply each index by its exact pitch
/// (127/5 mm per inch) along the final image axes. Zero pitch still creates
/// copies. Instance count overflow returns [`IoError::SizeOverflow`].
/// Reservation, native scalar and composition failures propagate through
/// [`IoError::Construction`]. A representable grid can still exhaust memory.
///
/// Clear exposure subtracts from preceding dark material. Aperture
/// holes are applied to flashes but ignored for nonzero-length strokes. Aperture
/// macro exposures, aperture blocks, negative unbounded image polarity,
/// non-circular curved strokes and partial circular strokes reaching
/// the interpolation center fail explicitly.
/// Quadrant-mode commands are ignored; offsets use the direct signed-center rule.
/// Image transforms act on positions/arc offsets, not the complete aperture shape;
/// circular interpolation requires finite nonzero scales of equal magnitude
/// in both the decimal and projected models.
///
/// Native composition uses the selected policy. Grid, clearance and orientation
/// checks use the crate's strict policy. Empty accumulated material can succeed. Both
/// stroke-carrier vectors are empty. Counts/allocations and parser work have no
/// total resource bound; only parser unwinding, not every downstream panic, is caught.
pub fn import_gerber_with_context(
    data: &[u8],
    context: GeometryContext,
) -> Result<GeometryOutcome<GerberImport>, IoError> {
    let decisions = GeometryDecisions::new(context);
    let region = parse_gerber(data, &decisions)?;
    Ok(decisions.finish((region, Vec::new(), Vec::new())))
}

/// Serializes a native filled region to Gerber.
/// Uses default options and strict decisions, consuming the separate certainty
/// outcome. Empty regions are rejected; output is projected and quantized, not native replay.
pub fn export_gerber(region: &CurveRegion2) -> Result<Vec<u8>, IoError> {
    export_gerber_with_options(region, GerberExportOptions::default())
}

#[allow(clippy::result_large_err)]
/// Checks record boundaries and field widths, catches parser unwinding and applies the parsed commands.
/// Parser diagnostics reject the entire document; no partial parse is adopted.
/// Preflight establishes that every selection follows its unique definition
/// and units precede use, so the document tables can serve the entire walk.
/// The interpreter must finish outside region and repeat blocks.
fn parse_gerber(
    gerber_data: &[u8],
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    let input = records::preflight(gerber_data)?;

    let reader = BufReader::new(Cursor::new(input.commands));
    let parsed = catch_unwind(AssertUnwindSafe(|| gerber_parser::parse(reader)))
        .map_err(|_| IoError::GerberParsing("Gerber parser panicked".to_string()))?;
    let doc = parsed.map_err(|(_doc, error)| IoError::GerberParsing(format!("{error:?}")))?;

    let errors = doc.errors();
    if !errors.is_empty() {
        let message = errors
            .iter()
            .map(|error| error.to_string())
            .collect::<Vec<_>>()
            .join("; ");
        return Err(IoError::GerberParsing(message));
    }

    let units = doc.units.ok_or_else(|| {
        IoError::MalformedInput("Gerber input does not declare units".into())
    })?;
    let mut state = ImportState::new(units, input.parameters, input.lengths, decisions);
    for command in doc.commands() {
        state.apply_command(command, &doc.apertures)?;
    }

    state.finish()
}

/// Total digits of a supported fixed-point field, excluding its sign.
/// The integer part uses one to six places. Both directions use at most
/// the serializer's six fractional places, including integral-only formats.
fn coordinate_width(integer: u8, decimal: u8) -> Option<u8> {
    ((1..=6).contains(&integer) && decimal <= 6).then(|| integer + decimal)
}

/// Exports with caller-selected encoding and strict native projection decisions.
/// Consumes the separate outcome from [`export_gerber_with_options_and_context`].
pub fn export_gerber_with_options(
    region: &CurveRegion2,
    options: GerberExportOptions,
) -> Result<Vec<u8>, IoError> {
    export_gerber_with_options_and_context(region, options, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Exports projected curve topology with the selected policy and aggregate certainty.
///
/// Rejects incremental encoding and empty input, then requests native finite
/// region profiles at tolerance `1e-3` in native millimeter coordinates. Material
/// and its holes share one Gerber region block. All emitted interpolation is
/// linear; a small circular aperture is declared for format completeness.
///
/// Native profile ownership must be decidable. Each binary64 sample is
/// converted exactly to the requested units (one inch is 127/5 mm) and
/// rounded once to the nearest grid point, ties to even. Invalid digit
/// counts fail before serialization. A rounding carry outside the field,
/// a collapsed contour or a change of signed area sign fails the export.
/// Adjacent duplicates are removed on the output grid.
///
/// These checks do not certify topology after projection or rounding.
/// New contacts, crossings and changes of nesting remain possible. The
/// certainty receipt covers native decisions. The bytes retain neither
/// the exact definitions nor the original source evidence.
pub fn export_gerber_with_options_and_context(
    region: &CurveRegion2,
    options: GerberExportOptions,
    context: GeometryContext,
) -> Result<GeometryOutcome<Vec<u8>>, IoError> {
    let decisions = GeometryDecisions::new(context);

    let grid = GerberGrid::new(options)?;
    let mut commands = vec![
        FunctionCode::GCode(GCode::Comment(CommentContent::String(
            "Generated by csgrs".to_string(),
        )))
        .into(),
        ExtendedCode::Unit(options.unit).into(),
        ExtendedCode::CoordinateFormat(options.coordinate_format).into(),
        ExtendedCode::LoadPolarity(Polarity::Dark).into(),
        ExtendedCode::ApertureDefinition(ApertureDefinition::new(
            10,
            Aperture::Circle(Circle::new(0.01)),
        ))
        .into(),
        FunctionCode::DCode(DCode::SelectAperture(10)).into(),
        FunctionCode::GCode(GCode::InterpolationMode(InterpolationMode::Linear)).into(),
    ];

    // Closed-region export consumes the native hypercurve boundary directly.
    // Supported boundary input is promoted into CurveRegion2/CurveString2 when
    // curves are constructed. Gerber coordinates are serialization output,
    // while geometric classification stays with hyper geometry; that split
    // follows Yap, "Towards Exact Geometric Computation," Computational
    // Geometry 7(1-2), 1997
    // (<https://doi.org/10.1016/0925-7721(95)00040-2>), and the finite-output
    // boundary described by Hobby, "Practical Segment Intersection with
    // Finite Precision Output," Computational Geometry 13(4), 1999
    // (<https://doi.org/10.1016/S0925-7721(99)00021-8>).
    if region.is_empty() {
        return Err(IoError::Geometry {
            format: "Gerber",
            detail: "cannot export empty geometry".into(),
        });
    }
    {
        let projection_options =
            FiniteProjectionOptions::try_new(1e-3).map_err(gerber_construction)?;
        let region_profiles = decisions
            .exact_curve(|| region.project_to_finite_profiles_exact(&projection_options))
            .map_err(gerber_construction)?;
        emit_region_profiles(&region_profiles, &mut commands, &grid, &decisions)?;
    }

    commands.push(FunctionCode::MCode(MCode::EndOfFile).into());

    let mut bytes = Vec::new();
    commands.serialize(&mut bytes)?;
    Ok(decisions.finish(bytes))
}

/// Modal Gerber interpreter accumulating native filled material and deferred dark exposures.
struct ImportState<'a> {
    /// Selected native policy and aggregate decision receipts for this import.
    decisions: &'a GeometryDecisions,
    /// Completed material up to the last dark flush/clear subtraction.
    curve: CurveRegion2,
    /// Consecutive dark exposure regions awaiting balanced union.
    pending_dark: Vec<CurveRegion2>,
    /// File unit used for newly supplied coordinates, dimensions and offsets.
    unit: Unit,
    /// Absolute versus incremental interpretation of supplied coordinates.
    coordinate_mode: CoordinateMode,
    /// Grid, projected and native positions at the last command with coordinates.
    pen: Pen,
    /// Previously defined D-code, resolved in the parser’s table on exposure.
    selected_aperture: Option<i32>,
    /// Linear or oriented circular interpolation mode.
    interpolation_mode: InterpolationMode,
    /// Dark union or clear subtraction applied to each completed exposure.
    polarity: Polarity,
    /// Modal aperture-local mirror, scale and rotation settings.
    aperture_transform: ApertureTransform,
    /// Modal image mapping for coordinates and circular offsets.
    image_transform: ImageTransform,
    /// Aperture arguments borrowed from the original declarations.
    parameters: HashMap<i32, &'a str>,
    /// Decimal-bearing transform and grid records, consumed in parser order.
    lengths: std::vec::IntoIter<&'a str>,
    /// Native image scale in image-axis order before mirroring.
    image_scale: Coord<Real>,
    /// Native image translation in millimeters after rotation.
    image_offset: Coord<Real>,
    /// Exact source scale for native flash lengths. Stroke samples use
    /// the binary64 factor stored in the aperture transform.
    flash_scale: Real,
    /// Optional grid of copies, whose spacing is fixed in millimeters when opened.
    step_repeat: Option<StepRepeatState>,
    /// Active region-contour accumulator, if region mode is open.
    region: Option<RegionBuilder<'a>>,
}

impl<'a> ImportState<'a> {
    /// Starts with empty material, origin coordinates, dark/linear/absolute modes and identity transforms.
    fn new(
        unit: Unit,
        parameters: HashMap<i32, &'a str>,
        lengths: Vec<&'a str>,
        decisions: &'a GeometryDecisions,
    ) -> Self {
        Self {
            decisions,
            curve: CurveRegion2::empty(),
            pending_dark: Vec::new(),
            unit,
            coordinate_mode: CoordinateMode::Absolute,
            pen: Pen {
                source: Coord { x: 0, y: 0 },
                finite: Coord { x: 0.0, y: 0.0 },
                native: [Real::zero(), Real::zero()],
            },
            selected_aperture: None,
            interpolation_mode: InterpolationMode::Linear,
            polarity: Polarity::Dark,
            aperture_transform: ApertureTransform::default(),
            image_transform: ImageTransform::default(),
            parameters,
            lengths: lengths.into_iter(),
            image_scale: Coord {
                x: Real::one(),
                y: Real::one(),
            },
            image_offset: Coord {
                x: Real::zero(),
                y: Real::zero(),
            },
            flash_scale: Real::one(),
            step_repeat: None,
            region: None,
        }
    }

    /// Rejects unclosed region/repeat blocks, flushes dark exposures and returns material, possibly empty.
    fn finish(mut self) -> Result<CurveRegion2, IoError> {
        if self.region.is_some() {
            return Err(IoError::MalformedInput(
                "Gerber input ends inside a region".into(),
            ));
        }
        if self.step_repeat.is_some() {
            return Err(IoError::MalformedInput(
                "Gerber input ends inside a step-repeat block".into(),
            ));
        }
        if self.lengths.len() != 0 {
            return Err(IoError::GerberParsing(
                "unconsumed transform or step-repeat record".into(),
            ));
        }
        self.flush_pending_dark()?;
        Ok(self.curve)
    }

    /// Match the next original decimal record to its typed command.
    /// Reject a mismatch before applying another command's parameters.
    fn arguments(&mut self, prefix: &str) -> Result<&'a str, IoError> {
        self.lengths
            .next()
            .and_then(|record| record.strip_prefix(prefix)?.strip_suffix("*%"))
            .ok_or_else(|| {
                IoError::GerberParsing(format!("missing source record for {prefix}"))
            })
    }

    /// Updates modal state or executes one command in document order.
    /// Validate each standard aperture before use. Region closure constructs and
    /// applies an exposure. Metadata, macro bodies, quadrant modes and EOF are
    /// ignored here. EOF does not itself terminate this command loop.
    /// Image settings do not change stored positions or earlier exposures.
    fn apply_command(
        &mut self,
        command: &Command,
        apertures: &HashMap<i32, Aperture>,
    ) -> Result<(), IoError> {
        match command {
            Command::ExtendedCode(ExtendedCode::CoordinateFormat(format)) => {
                self.coordinate_mode = format.coordinate_mode;
            },
            Command::ExtendedCode(ExtendedCode::Unit(unit)) => {
                self.unit = *unit;
            },
            Command::FunctionCode(FunctionCode::GCode(GCode::InterpolationMode(mode))) => {
                self.interpolation_mode = *mode;
            },
            Command::ExtendedCode(ExtendedCode::LoadPolarity(polarity)) => {
                self.polarity = *polarity;
            },
            Command::ExtendedCode(ExtendedCode::LoadMirroring(mirroring)) => {
                self.aperture_transform.mirroring = *mirroring;
            },
            Command::ExtendedCode(ExtendedCode::LoadScaling(scaling)) => {
                self.flash_scale = decimal(self.arguments("%LS")?)?;
                self.aperture_transform.scaling = *scaling;
            },
            Command::ExtendedCode(ExtendedCode::LoadRotation(rotation)) => {
                self.aperture_transform.rotation = *rotation;
            },
            Command::ExtendedCode(ExtendedCode::StepAndRepeat(step_repeat)) => {
                self.apply_step_repeat(step_repeat)?;
            },
            Command::ExtendedCode(ExtendedCode::AxisSelect(axis_select)) => {
                self.image_transform.axis_select = *axis_select;
            },
            Command::ExtendedCode(ExtendedCode::MirrorImage(mirroring)) => {
                self.image_transform.mirroring = *mirroring;
            },
            Command::ExtendedCode(ExtendedCode::OffsetImage(offset)) => {
                self.image_offset = image_axes(self.arguments("%OF")?, Some(self.unit))?;
                self.image_transform.offset = *offset;
            },
            Command::ExtendedCode(ExtendedCode::ScaleImage(scaling)) => {
                self.image_scale = image_axes(self.arguments("%SF")?, None)?;
                self.image_transform.scaling = *scaling;
            },
            Command::ExtendedCode(ExtendedCode::RotateImage(rotation)) => {
                self.image_transform.rotation = *rotation;
            },
            Command::ExtendedCode(ExtendedCode::ImagePolarity(polarity)) => {
                if matches!(polarity, ImagePolarity::Negative) {
                    return Err(IoError::Unsupported {
                        format: "Gerber",
                        detail: "negative image polarity has an unbounded background".into(),
                    });
                }
                self.polarity = Polarity::Dark;
            },
            Command::ExtendedCode(ExtendedCode::ApertureBlock(_)) => {
                return Err(IoError::Unsupported {
                    format: "Gerber",
                    detail: "aperture blocks are not supported".into(),
                });
            },
            Command::ExtendedCode(ExtendedCode::ApertureDefinition(definition)) => {
                validate_aperture_definition(&definition.aperture)?;
            },
            Command::ExtendedCode(
                ExtendedCode::ApertureMacro(_)
                | ExtendedCode::FileAttribute(_)
                | ExtendedCode::ObjectAttribute(_)
                | ExtendedCode::ApertureAttribute(_)
                | ExtendedCode::DeleteAttribute(_)
                | ExtendedCode::ImageName(_),
            ) => {},
            Command::FunctionCode(FunctionCode::GCode(GCode::RegionMode(enabled))) => {
                if *enabled {
                    if self.region.is_some() {
                        return Err(IoError::MalformedInput(
                            "Gerber region mode was opened while already active".into(),
                        ));
                    }
                    self.region = Some(RegionBuilder::new(self.decisions));
                } else {
                    let region = self.region.take().ok_or_else(|| {
                        IoError::MalformedInput(
                            "Gerber region mode was closed while not active".into(),
                        )
                    })?;
                    let curve = region.into_curve()?;
                    self.apply_polarity(curve)?;
                }
            },
            Command::FunctionCode(FunctionCode::DCode(DCode::SelectAperture(code))) => {
                self.selected_aperture = Some(*code);
            },
            Command::FunctionCode(FunctionCode::DCode(DCode::Operation(operation))) => {
                self.apply_operation(operation, apertures)?;
            },
            Command::FunctionCode(FunctionCode::GCode(GCode::Unit(unit))) => {
                self.unit = *unit;
            },
            Command::FunctionCode(FunctionCode::GCode(GCode::CoordinateMode(mode))) => {
                self.coordinate_mode = *mode;
            },
            Command::FunctionCode(FunctionCode::GCode(
                GCode::QuadrantMode(_) | GCode::Comment(_) | GCode::SelectAperture,
            ))
            | Command::FunctionCode(FunctionCode::MCode(MCode::EndOfFile)) => {},
        }

        Ok(())
    }

    /// Open a nonnested grid with positive counts. Recover the validated
    /// unsigned I/J decimals directly from the input, including a trailing
    /// decimal point. Zero pitch repeats a location. Image transforms do
    /// not remap these offsets. An unmatched close or missing pair fails.
    fn apply_step_repeat(&mut self, step_repeat: &StepAndRepeat) -> Result<(), IoError> {
        self.step_repeat = match *step_repeat {
            StepAndRepeat::Open {
                repeat_x, repeat_y, ..
            } => {
                if self.step_repeat.is_some() {
                    return Err(IoError::MalformedInput(
                        "Gerber step-repeat was opened while already active".into(),
                    ));
                }
                if repeat_x == 0 || repeat_y == 0 {
                    return Err(IoError::MalformedInput(
                        "Gerber step-repeat requires positive counts".into(),
                    ));
                }
                let (x, y) = self
                    .arguments("%SRX")?
                    .split_once('I')
                    .and_then(|(_, pitch)| pitch.split_once('J'))
                    .ok_or_else(|| {
                        IoError::GerberParsing("missing step-repeat pitch".into())
                    })?;
                Some(StepRepeatState {
                    repeat_x,
                    repeat_y,
                    distance_x: decimal_mm(x, self.unit)?,
                    distance_y: decimal_mm(y, self.unit)?,
                })
            },
            StepAndRepeat::Close => {
                if self.step_repeat.is_none() {
                    return Err(IoError::MalformedInput(
                        "Gerber step-repeat was closed while not active".into(),
                    ));
                }
                None
            },
        };
        Ok(())
    }

    /// Queue dark copies directly. For a clear exposure, complete all
    /// translations before flushing dark material and subtracting in order.
    /// Preserve the native Boolean failure if composition cannot finish.
    fn apply_polarity(&mut self, curve: CurveRegion2) -> Result<(), IoError> {
        let mut clear = Vec::new();
        let output = match self.polarity {
            Polarity::Dark => &mut self.pending_dark,
            Polarity::Clear => &mut clear,
        };
        append_copies(output, curve, self.step_repeat.as_ref(), self.decisions)?;
        for copy in clear {
            self.flush_pending_dark()?;
            self.curve = self
                .decisions
                .exact_curve(|| {
                    self.curve
                        .boolean_region(&copy, hypercurve::BooleanOp::Difference)
                })
                .map_err(gerber_construction)?;
        }
        Ok(())
    }

    /// Merge consecutive dark objects through a balanced exact-Boolean tree.
    ///
    /// Dark Gerber exposure is a commutative union until a clear-polarity
    /// object appears. Pairwise rounds prevent a large accumulated region from
    /// being rebuilt for every flash or region while preserving command-order
    /// semantics at each clear boundary.
    /// Each union contributes certainty through `decisions`. On failure, consumed
    /// pending scratch state is not restored; the outer importer abandons this state.
    fn flush_pending_dark(&mut self) -> Result<(), IoError> {
        if self.pending_dark.is_empty() {
            return Ok(());
        }
        let mut level = std::mem::take(&mut self.pending_dark);
        while level.len() > 1 {
            let mut next = crate::solid::reserved(level.len().div_ceil(2))
                .map_err(gerber_construction)?;
            let mut profiles = level.into_iter();
            while let Some(left) = profiles.next() {
                let Some(right) = profiles.next() else {
                    next.push(left);
                    break;
                };
                next.push(
                    self.decisions
                        .exact_curve(|| {
                            left.boolean_region(&right, hypercurve::BooleanOp::Union)
                        })
                        .map_err(gerber_construction)?,
                );
            }
            level = next;
        }
        let dark = level
            .pop()
            .expect("nonempty pending dark level retains one profile");
        self.curve = if self.curve.is_empty() {
            dark
        } else {
            self.decisions
                .exact_curve(|| self.curve.boolean_region(&dark, hypercurve::BooleanOp::Union))
                .map_err(gerber_construction)?
        };
        Ok(())
    }

    /// Resolves the source grid point before projecting it to image millimeters.
    /// Omitted absolute axes retain their values and omitted increments are zero.
    /// An absent coordinate record keeps both pen positions unchanged.
    fn resolve_coordinates(&self, coords: Option<&Coordinates>) -> Result<Pen, IoError> {
        let Some(coords) = coords else {
            return Ok(self.pen.clone());
        };
        let axis = |value: Option<CoordinateNumber>, current| {
            let Some(value) = value else {
                return Ok(current);
            };
            let ticks = source_ticks(value, self.unit)?;
            Ok::<_, IoError>(match self.coordinate_mode {
                CoordinateMode::Absolute => ticks,
                CoordinateMode::Incremental => current + ticks,
            })
        };
        let source = Coord {
            x: axis(coords.x, self.pen.source.x)?,
            y: axis(coords.y, self.pen.source.y)?,
        };
        let image = self
            .image_transform
            .apply_point(source.millimeters(), unit_scale(self.unit))?;
        let (x, y) = self.image_transform.axes(source);
        let component = |ticks, scale: &Real| {
            (Real::from(ticks) * scale / Real::from(10_000_000)).map_err(gerber_construction)
        };
        let exact = self.image_transform.orient(
            component(x, &self.image_scale.x)?,
            component(y, &self.image_scale.y)?,
        );
        Ok(Pen {
            source,
            finite: image,
            native: [
                exact.x + &self.image_offset.x,
                exact.y + &self.image_offset.y,
            ],
        })
    }

    /// Executes a move, interpolation or flash using current coordinate/image/aperture modes.
    /// Preflight pairs I/J offsets with circular draws. Region interpolation keeps
    /// the resolved endpoint as both contour vertex and pen position, with no
    /// aperture required. Outside regions, strokes require a selected aperture
    /// with a definition. Flashes also apply inside regions, independently of
    /// the contour accumulator. Rejects merged endpoints before a line can
    /// become a flash. Errors abort the import before publication.
    fn apply_operation(
        &mut self,
        operation: &Operation,
        apertures: &HashMap<i32, Aperture>,
    ) -> Result<(), IoError> {
        match operation {
            Operation::Move(coords) => {
                self.pen = self.resolve_coordinates(coords.as_ref())?;
                if let Some(region) = &mut self.region {
                    region.move_to(&self.pen)?;
                }
            },
            Operation::Interpolate(coords, offset) => {
                let next = self.resolve_coordinates(coords.as_ref())?;
                let (source_target, target) = (next.source, next.finite);
                let arc = match (self.interpolation_mode, offset) {
                    (InterpolationMode::Linear, _) | (_, None) => {
                        if self.pen.finite == target
                            && (self.pen.source != source_target
                                || self.pen.native != next.native)
                        {
                            return Err(IoError::UnrepresentableCoordinate {
                                format: "Gerber",
                                field: "linear interpolation endpoints",
                                target: "f64",
                            });
                        }
                        None
                    },
                    (
                        InterpolationMode::ClockwiseCircular
                        | InterpolationMode::CounterclockwiseCircular,
                        Some(offset),
                    ) => {
                        let reversed = self
                            .image_transform
                            .circular_orientation_reversed(&self.image_scale)?;
                        let axis = |value: Option<CoordinateNumber>| {
                            value.map_or(Ok(0), |n| source_ticks(n, self.unit))
                        };
                        let offset = Coord {
                            x: axis(offset.x)?,
                            y: axis(offset.y)?,
                        };
                        let clockwise =
                            self.interpolation_mode == InterpolationMode::ClockwiseCircular;
                        let extent =
                            arc_extent(self.pen.source, source_target, offset, clockwise)?;
                        Some(circular_interpolation(
                            self.pen.finite,
                            target,
                            self.image_transform.apply_vector(offset.millimeters())?,
                            clockwise ^ reversed,
                            extent,
                        )?)
                    },
                };

                if let Some(region) = &mut self.region {
                    region.interpolate(&self.pen, &next, arc.as_ref())?;
                } else {
                    let Some(code) = self.selected_aperture else {
                        return Err(IoError::MalformedInput(
                            "Gerber interpolation has no selected aperture".into(),
                        ));
                    };
                    let Some(aperture) = apertures.get(&code) else {
                        return Err(IoError::MalformedInput(format!(
                            "Gerber interpolation references unknown aperture D{code}"
                        )));
                    };

                    let curve = match &arc {
                        Some(arc) => trace_arc_to_curve(
                            aperture,
                            arc,
                            unit_scale(self.unit),
                            self.aperture_transform,
                            self.decisions,
                        )?,
                        None if self.pen.finite == target => {
                            self.flash_to_curve(code, aperture)?
                        },
                        None => trace_to_curve(
                            aperture,
                            self.pen.finite,
                            target,
                            unit_scale(self.unit),
                            self.aperture_transform,
                            self.decisions,
                        )?,
                    };
                    self.apply_polarity(curve)?;
                }
                self.pen = next;
            },
            Operation::Flash(coords) => {
                self.pen = self.resolve_coordinates(coords.as_ref())?;

                let Some(code) = self.selected_aperture else {
                    return Err(IoError::MalformedInput(
                        "Gerber flash has no selected aperture".into(),
                    ));
                };
                let Some(aperture) = apertures.get(&code) else {
                    return Err(IoError::MalformedInput(format!(
                        "Gerber flash references unknown aperture D{code}"
                    )));
                };
                let curve = self.flash_to_curve(code, aperture)?;
                self.apply_polarity(curve)?;
            },
        }

        Ok(())
    }
}

/// One resolved command position. Later mode changes do not move the pen.
#[derive(Clone)]
struct Pen {
    /// Tenths of a nanometer before image transforms, for modal increments and arc class.
    source: Coord<i128>,
    /// Projected position for sampled strokes and arc checks.
    finite: Coord<f64>,
    /// Exact transformed position in millimeters for flashes and straight rings.
    native: [Real; 2],
}

/// Assemble each ring in one coordinate model. Straight rings use the
/// native grid. An arc selects the sampled model for the entire ring.
struct RegionBuilder<'a> {
    /// Shared predicate policy and receipts for contour and region admission.
    decisions: &'a GeometryDecisions,
    /// Projected vertices including command positions before the first arc.
    projected: Vec<[f64; 2]>,
    /// Exact command positions until the first arc discards this alternative.
    linear: Option<Vec<[Real; 2]>>,
    /// Completed contours awaiting EvenOdd native admission.
    rings: Vec<Contour2>,
}

/// Validated repeat counts and exact decimal spacing captured when a step-repeat block opens.
#[derive(Debug)]
struct StepRepeatState {
    /// Number of copies along X, including the zero-offset copy.
    repeat_x: u32,
    /// Number of copies along Y, including the zero-offset copy.
    repeat_y: u32,
    /// Millimeter X spacing, before multiplication by the instance index.
    distance_x: Real,
    /// Millimeter Y spacing, before multiplication by the instance index.
    distance_y: Real,
}

/// Modal aperture-local settings; dimensions absorb scale before mirror/rotation application.
#[derive(Clone, Copy, Debug)]
struct ApertureTransform {
    /// Sign changes applied in the local aperture frame.
    mirroring: Mirroring,
    /// Uniform dimension multiplier, validated only when dimensions are consumed.
    scaling: Scaling,
    /// Counterclockwise rotation in degrees after mirroring.
    rotation: Rotation,
}

impl Default for ApertureTransform {
    /// Selects no mirror, unit dimension scale and zero-degree rotation.
    fn default() -> Self {
        Self {
            mirroring: Mirroring::None,
            scaling: Scaling { scale: 1.0 },
            rotation: Rotation { rotation: 0.0 },
        }
    }
}

/// Modal finite image transform applied to source positions and offset vectors.
#[derive(Clone, Copy, Debug)]
struct ImageTransform {
    /// Identity or swapped source axes, applied first.
    axis_select: AxisSelect,
    /// Image-axis sign changes applied after component scaling.
    mirroring: ImageMirroring,
    /// File-unit translation applied last to points, never to vectors.
    offset: ImageOffset,
    /// Independent image-axis scale factors.
    scaling: ImageScaling,
    /// Counterclockwise image rotation by a whole number of quarter turns.
    rotation: ImageRotation,
}

/// Finite center/radius/sweep interpretation of one circular interpolation command.
#[derive(Clone, Debug)]
struct CircularInterpolation {
    /// Image-space start plus transformed I/J offset, in millimeters.
    center: Coord<f64>,
    /// Positive start-to-center binary64 hypot radius.
    radius: f64,
    /// Start polar angle in radians.
    start_angle: f64,
    /// Signed radian travel after mode and image-orientation handling.
    sweep: f64,
    /// Whether the parsed source pen returns to its initial grid position.
    full_circle: bool,
}

impl Default for ImageTransform {
    /// Selects AXBY, no mirror/offset, unit scales and no image rotation.
    fn default() -> Self {
        Self {
            axis_select: AxisSelect::AXBY,
            mirroring: ImageMirroring::None,
            offset: ImageOffset::default(),
            scaling: ImageScaling::default(),
            rotation: ImageRotation::None,
        }
    }
}

impl<'a> RegionBuilder<'a> {
    /// Begin with an empty straight contour.
    const fn new(decisions: &'a GeometryDecisions) -> Self {
        Self {
            decisions,
            projected: Vec::new(),
            linear: Some(Vec::new()),
            rings: Vec::new(),
        }
    }

    /// Keep the projected endpoint available if a later command adds an arc.
    fn push(&mut self, point: &Pen) -> Result<(), IoError> {
        crate::solid::reserve_additional(&mut self.projected, 1)
            .map_err(gerber_construction)?;
        self.projected.push(point_from_coord(point.finite));
        if let Some(linear) = &mut self.linear {
            crate::solid::reserve_additional(linear, 1).map_err(gerber_construction)?;
            linear.push(point.native.clone());
        }
        Ok(())
    }

    /// Finish the prior ring and start a fresh contour at the supplied pen.
    fn move_to(&mut self, point: &Pen) -> Result<(), IoError> {
        self.finish_ring()?;
        self.push(point)
    }

    /// Seed a missing move from the previous pen. An arc keeps both
    /// projected joints and inserts only interior samples. Reject an arc
    /// flattened by projection before admitting the surrounding contour.
    fn interpolate(
        &mut self,
        start: &Pen,
        end: &Pen,
        arc: Option<&CircularInterpolation>,
    ) -> Result<(), IoError> {
        if self.projected.is_empty() {
            self.push(start)?;
        }
        let Some(arc) = arc else {
            return self.push(end);
        };
        self.linear = None;
        let first = self.projected.len() - 1;
        let samples = arc_samples(arc.center, arc.radius, arc.start_angle, arc.sweep, 32);
        let count = samples.len();
        crate::solid::reserve_additional(&mut self.projected, count - 1)
            .map_err(gerber_construction)?;
        self.projected
            .extend(samples.skip(1).take(count - 2).map(point_from_coord));
        self.push(end)?;
        require_planar_span(&self.projected[first..])
    }

    /// Close a nonempty ring implicitly. Match finite-ring normalization
    /// by removing adjacent duplicates and a repeated closing endpoint
    /// from native input. Each new ring chooses its own coordinate model.
    fn finish_ring(&mut self) -> Result<(), IoError> {
        if self.projected.is_empty() {
            return Ok(());
        }
        if self.projected.len() < 3 {
            return Err(IoError::MalformedInput(
                "Gerber region contour has fewer than three points".into(),
            ));
        }
        let contour = self
            .decisions
            .exact_curve(|| match &mut self.linear {
                Some(ring) => {
                    ring.dedup();
                    if ring.first() == ring.last() {
                        ring.pop();
                    }
                    Contour2::from_real_ring(ring)
                },
                None => Contour2::from_finite_ring(&self.projected),
            })
            .map_err(gerber_construction)?;
        crate::solid::reserve_additional(&mut self.rings, 1).map_err(gerber_construction)?;
        self.rings.push(contour);
        self.projected.clear();
        self.linear.get_or_insert_default().clear();
        Ok(())
    }

    /// Admit closed contours under EvenOdd fill, retaining contour and
    /// arrangement errors and the aggregate predicate receipt.
    fn into_curve(mut self) -> Result<CurveRegion2, IoError> {
        self.finish_ring()?;
        if self.rings.is_empty() {
            return Err(IoError::MalformedInput(
                "Gerber region contains no valid closed contours".into(),
            ));
        }
        self.decisions
            .exact_curve(|| {
                CurveRegion2::try_from_native_boundary_contours(&self.rings, FillRule::EvenOdd)
            })
            .map_err(gerber_construction)
    }
}

/// Validated absolute output grid. At most twelve digits fit in either axis,
/// including the six implicit fractional digits used by the serializer.
struct GerberGrid {
    /// Requested file units, precision and zero omission.
    options: GerberExportOptions,
    /// Exclusive upper bound on the magnitude of a signed grid index.
    limit: u64,
    /// Exact multiplier from one output step to serializer millionths.
    millionths: i64,
}

impl GerberGrid {
    /// Check the parser's field limits before the serializer takes powers
    /// of ten, subtracts field widths or allocates zero padding.
    fn new(options: GerberExportOptions) -> Result<Self, IoError> {
        let format = options.coordinate_format;
        if format.coordinate_mode != CoordinateMode::Absolute {
            return Err(IoError::Unsupported {
                format: "Gerber",
                detail: "incremental-coordinate export is not supported".into(),
            });
        }
        let Some(width) = coordinate_width(format.integer, format.decimal) else {
            return Err(IoError::MalformedInput(format!(
                "Gerber coordinate format {}.{} requires 1–6 integer and 0–6 fractional digits",
                format.integer, format.decimal
            )));
        };
        Ok(Self {
            options,
            limit: 10_u64.pow(u32::from(width)),
            millionths: 10_i64.pow(u32::from(6 - format.decimal)),
        })
    }

    /// Round an exact binary64 millimeter value once to the nearest grid
    /// index. Fixed decimal output uses integer division for these rationals.
    /// Parsing the digits also normalizes signed zero and checks i64 capacity.
    fn index(&self, mm: &Real, field: &'static str) -> Result<i64, IoError> {
        let inches;
        let value = match self.options.unit {
            Unit::Millimeters => mm,
            Unit::Inches => {
                inches =
                    (mm * Real::from(5) / Real::from(127)).map_err(gerber_construction)?;
                &inches
            },
        };
        let mut digits = value
            .try_fixed_decimal(usize::from(self.options.coordinate_format.decimal), -4096)
            .map_err(gerber_construction)?;
        digits.retain(|c| c != '.');
        digits
            .parse::<i64>()
            .ok()
            .filter(|n| n.unsigned_abs() < self.limit)
            .ok_or(IoError::UnrepresentableCoordinate {
                format: "Gerber",
                field,
                target: "Gerber grid coordinate",
            })
    }

    /// Expand a checked index to exact millionths so serialization has
    /// no remaining fraction to round. Both products have magnitude below 10^12.
    fn coordinates(&self, [x, y]: [i64; 2]) -> Coordinates {
        Coordinates::new(
            CoordinateNumber::new(x * self.millionths),
            CoordinateNumber::new(y * self.millionths),
            self.options.coordinate_format,
        )
    }
}

/// Preserve the scalar, predicate or curve failure at the Gerber boundary.
fn gerber_construction(source: impl Into<crate::errors::ValidationError>) -> IoError {
    IoError::Construction {
        format: "Gerber",
        source: source.into(),
    }
}

/// Emit the native material and owned holes together in each G36/G37 block.
/// A failure on any contour discards the entire command buffer at the caller.
fn emit_region_profiles(
    profiles: &[FiniteRegionProfile2],
    commands: &mut Vec<Command>,
    grid: &GerberGrid,
    decisions: &GeometryDecisions,
) -> Result<(), IoError> {
    for profile in profiles {
        commands.push(FunctionCode::GCode(GCode::RegionMode(true)).into());
        for ring in std::iter::once(profile.material()).chain(profile.holes()) {
            emit_point_ring(ring.points(), commands, grid, decisions)?;
        }
        commands.push(FunctionCode::GCode(GCode::RegionMode(false)).into());
    }
    Ok(())
}

/// Compare signed areas on exact dyadics and integer output indices.
/// Drop adjacent repeats on the final grid and draw the closing edge once.
/// This local orientation test cannot exclude new self-contacts or crossings.
fn emit_point_ring(
    ring: &[[f64; 2]],
    commands: &mut Vec<Command>,
    grid: &GerberGrid,
    decisions: &GeometryDecisions,
) -> Result<(), IoError> {
    let mut points = crate::solid::reserved(ring.len()).map_err(gerber_construction)?;
    let mut indices = crate::solid::reserved(ring.len()).map_err(gerber_construction)?;
    for &[x, y] in ring {
        let x = required_real(x, "x")?;
        let y = required_real(y, "y")?;
        indices.push([grid.index(&x, "x")?, grid.index(&y, "y")?]);
        points.push(hyperlimit::Point2::new(x, y));
    }
    indices.dedup();
    if indices.first() == indices.last() {
        indices.pop();
    }
    let failure = IoError::UnrepresentableCoordinate {
        format: "Gerber",
        field: "contour",
        target: "Gerber grid ring with preserved orientation",
    };
    if indices.len() < 3 {
        return Err(failure);
    }
    let area = |vertices: &[hyperlimit::Point2]| {
        decisions
            .decide(
                hyperlimit::ring_area_sign(vertices, decisions.predicate_policy()),
                "Gerber contour signed area",
            )
            .map_err(gerber_construction)
    };
    let original = area(&points)?;
    points.clear();
    points.extend(
        indices
            .iter()
            .map(|&[x, y]| hyperlimit::Point2::new(x.into(), y.into())),
    );
    if original == hyperlimit::Sign::Zero || area(&points)? != original {
        return Err(failure);
    }
    let first = indices[0];
    commands.push(
        FunctionCode::DCode(DCode::Operation(Operation::Move(Some(
            grid.coordinates(first),
        ))))
        .into(),
    );
    for point in indices.into_iter().skip(1).chain([first]) {
        commands.push(
            FunctionCode::DCode(DCode::Operation(Operation::Interpolate(
                Some(grid.coordinates(point)),
                None,
            )))
            .into(),
        );
    }
    Ok(())
}

/// Recovers the parser's integer millionths and converts them to 0.1 nm ticks.
/// Validated grid coordinates have at most six digits on each side of the point. Verify the
/// candidate against the original number since its integer field is private.
/// Each increment is below 2^48 ticks. Even a 64-bit slice of commands cannot
/// overflow an i128 pen position or the difference of two such positions.
fn source_ticks(value: CoordinateNumber, unit: Unit) -> Result<i128, IoError> {
    let millionths = (f64::from(value) * 1_000_000.0).round() as i64;
    if CoordinateNumber::new(millionths) != value {
        return Err(IoError::UnrepresentableCoordinate {
            format: "Gerber",
            field: "source grid coordinate",
            target: "f64",
        });
    }
    Ok(i128::from(millionths)
        * match unit {
            Unit::Millimeters => 10,
            Unit::Inches => 254,
        })
}

impl Coord<i128> {
    /// Projects the accumulated grid coordinates to binary64 millimeters.
    /// Large sums may round in both the cast and the division.
    fn millimeters(self) -> Coord<f64> {
        Coord {
            x: self.x as f64 / 10_000_000.0,
            y: self.y as f64 / 10_000_000.0,
        }
    }
}

impl ImageTransform {
    /// Requires finite nonzero scales of equal magnitude in both models. Axis exchange and
    /// each individual sign flip reverse orientation. Quadrant rotations
    /// preserve it. No product of the scales needs to fit in binary64.
    fn circular_orientation_reversed(self, scale: &Coord<Real>) -> Result<bool, IoError> {
        let ImageScaling { a, b } = self.scaling;
        if !a.is_finite() || !b.is_finite() || a == 0.0 || b == 0.0 {
            return Err(IoError::MalformedInput(
                "Gerber circular interpolation requires finite nonzero image scales".into(),
            ));
        }
        if a.abs() != b.abs() || (scale.x != scale.y && scale.x != -&scale.y) {
            return Err(IoError::Unsupported {
                format: "Gerber",
                detail: "circular interpolation under non-uniform image scaling".into(),
            });
        }
        Ok(matches!(self.axis_select, AxisSelect::AYBX)
            ^ a.is_sign_negative()
            ^ b.is_sign_negative()
            ^ matches!(self.mirroring, ImageMirroring::A | ImageMirroring::B))
    }

    /// Applies the same linear map as I/J, then adds the unit-scaled image
    /// translation. Reject a nonfinite result even for a move without an
    /// exposure. Binary64 addition can still erase a small displacement.
    fn apply_point(self, point: Coord<f64>, unit_scale: f64) -> Result<Coord<f64>, IoError> {
        let mut point = self.apply_vector(point)?;
        point.x += self.offset.a * unit_scale;
        point.y += self.offset.b * unit_scale;
        if !point.x.is_finite() || !point.y.is_finite() {
            return Err(IoError::UnrepresentableCoordinate {
                format: "Gerber",
                field: "image point",
                target: "f64",
            });
        }
        Ok(point)
    }

    /// Exchanges axes, scales and mirrors in image coordinates, then applies
    /// the specified quarter turns by signed permutation. Translation is excluded.
    /// Fail on nonfinite products or nonzero components rounded to zero
    /// by a nonzero scale, before the final permutation.
    fn apply_vector(self, vector: Coord<f64>) -> Result<Coord<f64>, IoError> {
        let (x, y) = self.axes(vector);
        Ok(self.orient(
            scaled_value(x, self.scaling.a, "image vector")?,
            scaled_value(y, self.scaling.b, "image vector")?,
        ))
    }

    /// Exchange source axes before component scaling in either scalar model.
    fn axes<T>(self, vector: Coord<T>) -> (T, T) {
        match self.axis_select {
            AxisSelect::AXBY => (vector.x, vector.y),
            AxisSelect::AYBX => (vector.y, vector.x),
        }
    }

    /// Apply mirroring and quarter turns by signed permutations after scaling.
    fn orient<T: std::ops::Neg<Output = T>>(self, mut x: T, mut y: T) -> Coord<T> {
        if matches!(self.mirroring, ImageMirroring::A | ImageMirroring::AB) {
            x = -x;
        }
        if matches!(self.mirroring, ImageMirroring::B | ImageMirroring::AB) {
            y = -y;
        }
        match self.rotation {
            ImageRotation::None => Coord { x, y },
            ImageRotation::CCW_90 => Coord { x: -y, y: x },
            ImageRotation::CCW_180 => Coord { x: -x, y: -y },
            ImageRotation::CCW_270 => Coord { x: y, y: -x },
        }
    }
}

/// Check parsed standard dimensions even when no exposure follows. A
/// zero outer dimension can label a region tool, but cannot hold a hole.
/// Preflight resolved macro names. Macro exposures remain unsupported.
fn validate_aperture_definition(aperture: &Aperture) -> Result<(), IoError> {
    let length = |value: f64| {
        if value.is_finite() && value >= 0.0 {
            Ok(value)
        } else {
            Err(IoError::MalformedInput(
                "Gerber aperture dimensions must be finite and nonnegative".into(),
            ))
        }
    };
    let (span, sides, hole) = match aperture {
        Aperture::Circle(c) => (length(c.diameter)?, None, c.hole_diameter),
        Aperture::Rectangle(r) | Aperture::Obround(r) => {
            (length(r.x)?.min(length(r.y)?), None, r.hole_diameter)
        },
        Aperture::Polygon(p) => {
            if p.vertices < 3 || p.rotation.is_some_and(|angle| !angle.is_finite()) {
                return Err(IoError::MalformedInput(
                    "Gerber polygon aperture requires at least three vertices and finite rotation".into(),
                ));
            }
            (length(p.diameter)?, Some(p.vertices), p.hole_diameter)
        },
        Aperture::Macro(..) => return Ok(()),
    };
    if let Some(hole) = hole
        && !aperture_hole_fits(span, sides, hole)?
    {
        return Err(IoError::MalformedInput(
            "Gerber aperture hole must be positive and strictly inside the aperture".into(),
        ));
    }
    Ok(())
}

/// Compare a centered circular hole with the diameter of the inscribed
/// disk. For a regular polygon the span is the circumdiameter and the
/// center-to-edge distance is half the span times cos(π/n). Use a strict
/// scalar decision on the exact binary inputs, including at tangency.
/// For circles, rectangles and obrounds the span is the disk diameter.
fn aperture_hole_fits(span: f64, sides: Option<u8>, hole: f64) -> Result<bool, IoError> {
    if !hole.is_finite() || hole <= 0.0 || hole >= span {
        return Ok(false);
    }
    if sides.is_none() {
        return Ok(true);
    }
    native_hole_fits(
        &required_real(span, "polygon diameter")?,
        sides,
        &required_real(hole, "polygon hole diameter")?,
    )
}

/// Require positive clearance in the consumed scalar model. Inputs are
/// positive diameters. Only polygons require an inscribed-disk correction.
fn native_hole_fits(span: &Real, sides: Option<u8>, hole: &Real) -> Result<bool, IoError> {
    let clearance = if let Some(n) = sides {
        let fraction = (Real::one() / Real::from(n)).map_err(gerber_construction)?;
        span * fraction.cos_pi() - hole
    } else {
        span - hole
    };
    let sign = GeometryDecisions::new(GeometryContext::STRICT)
        .sign(&clearance, "Gerber aperture hole clearance")
        .map_err(gerber_construction)?;
    Ok(sign == hyperreal::RealSign::Positive)
}

/// Decode optional A and B fields after dependency validation. Omitted
/// offsets default to zero and omitted scale factors to one. For scales
/// use the identity conversion so both values remain dimensionless.
fn image_axes(raw: &str, unit: Option<Unit>) -> Result<Coord<Real>, IoError> {
    let default = if unit.is_some() { "0" } else { "1" };
    let parse = |value: &str| match unit {
        Some(unit) => decimal_mm(value, unit),
        None => decimal(value),
    };
    let (a, b) = raw.split_once('B').unwrap_or((raw, default));
    Ok(Coord {
        x: parse(a.strip_prefix('A').unwrap_or(default))?,
        y: parse(b)?,
    })
}

/// Read a decimal length with the same unit conversion for aperture
/// dimensions and repeat pitches. The dependency checked the grammar.
/// An inch is exactly 127/5 millimeters.
fn decimal_mm(raw: &str, unit: Unit) -> Result<Real, IoError> {
    let value = decimal(raw)?;
    match unit {
        Unit::Millimeters => Ok(value),
        Unit::Inches => (value * Real::from(127) / Real::from(5)).map_err(gerber_construction),
    }
}

/// Read a checked length or scale. A trailing point is legal even
/// without fractional digits.
fn decimal(raw: &str) -> Result<Real, IoError> {
    let raw = raw.trim();
    raw.strip_suffix('.')
        .unwrap_or(raw)
        .parse::<Real>()
        .map_err(gerber_construction)
}

/// A flash length in local construction units. The finite value enforces
/// the parser and scaling limits. The native value determines geometry.
struct FlashLength {
    /// Scaled binary64 value used to recheck the existing clearance limit.
    projected: f64,
    /// Exact scaled decimal, or the promoted binary64 length when the
    /// complete flash uses the subnormal construction frame.
    native: Real,
}

/// Halve after promotion so the smallest diameter has a nonzero native radius.
fn aperture_half(value: &Real) -> Result<Real, IoError> {
    (value / Real::from(2)).map_err(gerber_construction)
}

/// Recheck projected and native clearance before subtracting a centered
/// 64-sided polygon. Preserve both construction and subtraction receipts.
fn subtract_flash_hole(
    outer: CurveRegion2,
    span: &FlashLength,
    sides: Option<u8>,
    hole: Option<FlashLength>,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    let Some(hole) = hole else { return Ok(outer) };
    if !aperture_hole_fits(span.projected, sides, hole.projected)? {
        return Err(IoError::UnrepresentableCoordinate {
            format: "Gerber",
            field: "aperture hole clearance",
            target: "f64",
        });
    }
    if !native_hole_fits(&span.native, sides, &hole.native)? {
        return Err(IoError::MalformedInput(
            "Gerber aperture hole must clear the exact aperture edges".into(),
        ));
    }
    let inner = curve::circle_with_context(
        aperture_half(&hole.native)?,
        64,
        GeometryContext::new(decisions.predicate_policy()),
    )
    .map(|outcome| decisions.consume_geometry(outcome))
    .map_err(gerber_construction)?;
    add_aperture_hole(outer, inner, decisions)
}

impl ImportState<'_> {
    /// Construct a standard flash at the current pen position, with local
    /// mirroring and rotation after hole subtraction. Preserve exact decimal
    /// dimensions and scale so abutting copies share their edge. When the
    /// largest scaled length is subnormal, use the parsed binary64 model
    /// in a local power-of-two frame and restore millimeters before placement.
    /// Circles have 64 sides and obrounds sixteen chords per quarter.
    fn flash_to_curve(&self, code: i32, aperture: &Aperture) -> Result<CurveRegion2, IoError> {
        let largest = match aperture {
            Aperture::Circle(c) => c.diameter,
            Aperture::Rectangle(r) | Aperture::Obround(r) => r.x.max(r.y),
            Aperture::Polygon(p) => p.diameter,
            Aperture::Macro(..) => {
                return Err(IoError::Unsupported {
                    format: "Gerber",
                    detail: "aperture macro flashes are not supported".into(),
                });
            },
        };
        let raw = self.parameters.get(&code).ok_or_else(|| {
            IoError::GerberParsing(format!("missing aperture source D{code}"))
        })?;
        let scaled = |size| {
            self.aperture_transform
                .scale_length(size * unit_scale(self.unit))
        };
        let normalize = scaled(largest)?.is_subnormal();
        let length = |index, size| -> Result<FlashLength, IoError> {
            let projected = positive(scaled(size)?, "aperture dimension")?;
            if normalize {
                let projected = projected / f64::MIN_POSITIVE;
                return Ok(FlashLength {
                    projected,
                    native: required_real(projected, "aperture dimension")?,
                });
            }
            let text = raw.split('X').nth(index).ok_or_else(|| {
                IoError::GerberParsing(format!("missing aperture parameter for D{code}"))
            })?;
            let native = decimal_mm(text, self.unit)? * &self.flash_scale;
            Ok(FlashLength { projected, native })
        };
        let decisions = self.decisions;
        let context = GeometryContext::new(decisions.predicate_policy());
        let mut curve = match aperture {
            Aperture::Circle(c) => {
                let diameter = length(0, c.diameter)?;
                let disk = decisions.consume_geometry(
                    curve::circle_with_context(aperture_half(&diameter.native)?, 64, context)
                        .map_err(gerber_construction)?,
                );
                subtract_flash_hole(
                    disk,
                    &diameter,
                    None,
                    c.hole_diameter.map(|h| length(1, h)).transpose()?,
                    decisions,
                )?
            },
            Aperture::Rectangle(r) | Aperture::Obround(r) => aperture_rect_curve(
                length(0, r.x)?,
                length(1, r.y)?,
                r.hole_diameter.map(|h| length(2, h)).transpose()?,
                matches!(aperture, Aperture::Obround(_)),
                decisions,
            )?,
            Aperture::Polygon(p) => {
                let diameter = length(0, p.diameter)?;
                let polygon = decisions.consume_geometry(
                    curve::regular_ngon_with_context(
                        p.vertices as usize,
                        aperture_half(&diameter.native)?,
                        context,
                    )
                    .map_err(gerber_construction)?,
                );
                let rotated = decisions.consume_geometry(
                    curve::rotated_with_context(
                        &polygon,
                        required_real(p.rotation.unwrap_or(0.0), "polygon rotation")?,
                        context,
                    )
                    .map_err(gerber_construction)?,
                );
                subtract_flash_hole(
                    rotated,
                    &diameter,
                    Some(p.vertices),
                    p.hole_diameter.map(|h| length(3, h)).transpose()?,
                    decisions,
                )?
            },
            Aperture::Macro(..) => unreachable!("macro rejected before dimension conversion"),
        };
        if normalize {
            let unit = required_real(f64::MIN_POSITIVE, "flash scale")?;
            curve = decisions.consume_geometry(
                curve::scaled_with_context(&curve, unit.clone(), unit, context)
                    .map_err(gerber_construction)?,
            );
        }
        curve = apply_aperture_transform(curve, self.aperture_transform, decisions)?;
        curve::translated_with_context(
            &curve,
            self.pen.native[0].clone(),
            self.pen.native[1].clone(),
            context,
        )
        .map(|outcome| decisions.consume_geometry(outcome))
        .map_err(gerber_construction)
    }
}

/// Subtracts a centered aperture hole with native regularized Boolean decisions.
/// Consume operation certainty and retain the exact Boolean failure.
/// This operation alone does not certify containment of the hole in the aperture.
fn add_aperture_hole(
    outer: CurveRegion2,
    hole: CurveRegion2,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    decisions
        .exact_curve(|| outer.boolean_region(&hole, hypercurve::BooleanOp::Difference))
        .map_err(gerber_construction)
}

impl ApertureTransform {
    /// Apply the modal scale to a millimeter dimension. Reject nonfinite
    /// results and lost nonzero lengths. Callers check positivity.
    fn scale_length(self, value: f64) -> Result<f64, IoError> {
        scaled_value(value, self.scaling.scale, "scaled aperture dimension")
    }

    /// A sampled stroke needs a representable binary64 half dimension.
    /// Flashes instead halve after promotion to the native scalar.
    fn stroke_half(self, value: f64) -> Result<f64, IoError> {
        scaled_value(self.scale_length(value)?, 0.5, "stroke half dimension")
    }
}

/// Builds a centered rectangle or sampled obround with an optional circular hole.
/// Requires positive scaled dimensions; an obround uses half the smaller dimension
/// as radius and sixteen chords per quarter. A hole must be positive and smaller
/// than both dimensions. Mirror/rotation are applied by the caller afterward.
fn aperture_rect_curve(
    width: FlashLength,
    height: FlashLength,
    hole: Option<FlashLength>,
    rounded: bool,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    let context = GeometryContext::new(decisions.predicate_policy());
    let min = match GeometryDecisions::new(GeometryContext::STRICT)
        .sign(
            &(&width.native - &height.native),
            "Gerber aperture shorter axis",
        )
        .map_err(gerber_construction)?
    {
        hyperreal::RealSign::Positive => &height,
        _ => &width,
    };
    let outer = if rounded {
        curve::rounded_rectangle_with_context(
            width.native.clone(),
            height.native.clone(),
            aperture_half(&min.native)?,
            16,
            context,
        )
    } else {
        curve::rectangle_with_context(width.native.clone(), height.native.clone(), context)
    }
    .map(|outcome| decisions.consume_geometry(outcome))
    .map_err(gerber_construction)?;
    let centered = curve::translated_with_context(
        &outer,
        -aperture_half(&width.native)?,
        -aperture_half(&height.native)?,
        context,
    )
    .map(|outcome| decisions.consume_geometry(outcome))
    .map_err(gerber_construction)?;
    subtract_flash_hole(centered, min, None, hole, decisions)
}

/// Builds a straight standard-aperture exposure from the hull of endpoint outlines.
/// The caller routes equal endpoints through flash construction. Nonzero-length strokes
/// ignore aperture holes; circles use sampled caps, other standard apertures use
/// finite outlines, and macros fail. Hull predicates use the crate's strict policy.
fn trace_to_curve(
    aperture: &Aperture,
    start: Coord<f64>,
    end: Coord<f64>,
    unit_scale: f64,
    aperture_transform: ApertureTransform,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    match aperture {
        Aperture::Circle(circle) => {
            let radius = aperture_transform.stroke_half(circle.diameter * unit_scale)?;
            linear_circular_sweep_curve(start, end, radius, decisions)
        },
        Aperture::Rectangle(_) | Aperture::Obround(_) | Aperture::Polygon(_) => {
            let points = aperture_outline_points(aperture, unit_scale, aperture_transform)?;
            let swept_points = points
                .iter()
                .flat_map(|point| {
                    [
                        Coord {
                            x: point.x + start.x,
                            y: point.y + start.y,
                        },
                        Coord {
                            x: point.x + end.x,
                            y: point.y + end.y,
                        },
                    ]
                })
                .collect::<Vec<_>>();
            polygon_from_coords(convex_hull(swept_points)?, decisions)
        },
        Aperture::Macro(..) => Err(IoError::Unsupported {
            format: "Gerber",
            detail: "aperture macro strokes are not supported".into(),
        }),
    }
}

/// Forms a finite capsule from the hull of two translated 64-point circles.
/// Requires positive aperture radius and promotes the sampled hull to a native
/// region. No analytic capsule error bound is established by these samples.
fn linear_circular_sweep_curve(
    start: Coord<f64>,
    end: Coord<f64>,
    radius: f64,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    let points = circle_points(positive(radius, "circular stroke radius")?, 64)
        .into_iter()
        .flat_map(|point| {
            [start, end].map(|center| Coord {
                x: point.x + center.x,
                y: point.y + center.y,
            })
        })
        .collect();
    polygon_from_coords(convex_hull(points)?, decisions)
}

/// Dispatches circular-aperture arc strokes, with scaled-radius validation in the sweep builder.
/// Ignores the aperture's hole; other aperture families fail explicitly.
fn trace_arc_to_curve(
    aperture: &Aperture,
    arc: &CircularInterpolation,
    unit_scale: f64,
    aperture_transform: ApertureTransform,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    match aperture {
        Aperture::Circle(circle) => {
            let radius = aperture_transform.stroke_half(circle.diameter * unit_scale)?;
            circular_arc_sweep_curve(arc, radius, decisions)
        },
        Aperture::Rectangle(_) | Aperture::Obround(_) | Aperture::Polygon(_) => {
            Err(IoError::Unsupported {
                format: "Gerber",
                detail: "curved strokes with non-circular apertures are not supported".into(),
            })
        },
        Aperture::Macro(..) => Err(IoError::Unsupported {
            format: "Gerber",
            detail: "aperture macro strokes are not supported".into(),
        }),
    }
}

/// Constructs a polygonal circular stroke from finite outer/inner arcs and end caps.
/// Full turns use 96-point circles and become a disk or annulus; partial turns
/// require a positive inner radius and use angular sampling with semicircular caps.
/// Native region construction resolves the sampled boundary. Sampling alone does
/// not certify the analytic sweep's topology or a geometric approximation bound.
fn circular_arc_sweep_curve(
    arc: &CircularInterpolation,
    aperture_radius: f64,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    if !aperture_radius.is_finite() || aperture_radius <= 0.0 {
        return Err(IoError::Geometry {
            format: "Gerber",
            detail: "circular aperture radius must be finite and positive".into(),
        });
    }
    let outer_radius = arc.radius + aperture_radius;
    let inner_radius = arc.radius - aperture_radius;
    if arc.full_circle {
        let outer = polygon_from_coords(
            translated_circle_points(arc.center, outer_radius, 96),
            decisions,
        )?;
        if inner_radius <= 0.0 {
            return Ok(outer);
        }
        let inner = polygon_from_coords(
            translated_circle_points(arc.center, inner_radius, 96),
            decisions,
        )?;
        return add_aperture_hole(outer, inner, decisions);
    }
    if inner_radius <= 0.0 {
        return Err(IoError::Unsupported {
            format: "Gerber",
            detail: "partial circular trace whose aperture reaches its interpolation center"
                .into(),
        });
    }

    let (start_angle, sweep) = if arc.sweep > 0.0 {
        (arc.start_angle, arc.sweep)
    } else {
        (arc.start_angle + arc.sweep, -arc.sweep)
    };
    let end_angle = start_angle + sweep;
    let mut boundary = arc_points(arc.center, outer_radius, start_angle, end_angle, false, 32);
    boundary.extend(
        arc_points(
            coord_on_circle(arc.center, arc.radius, end_angle),
            aperture_radius,
            end_angle,
            end_angle + std::f64::consts::PI,
            false,
            16,
        )
        .into_iter()
        .skip(1),
    );
    boundary.extend(
        arc_points(arc.center, inner_radius, end_angle, start_angle, true, 32)
            .into_iter()
            .skip(1),
    );
    boundary.extend(
        arc_points(
            coord_on_circle(arc.center, arc.radius, start_angle),
            aperture_radius,
            start_angle + std::f64::consts::PI,
            start_angle + std::f64::consts::TAU,
            false,
            16,
        )
        .into_iter()
        .skip(1),
    );
    polygon_from_coords(boundary, decisions)
}

/// Samples a standard aperture outline for a straight-stroke hull, ignoring holes.
/// Uses 64 circle points, four rectangle corners, sixteen segments per obround
/// quarter, or the polygon's vertex count. Dimensions absorb unit/aperture scale;
/// polygon rotation and aperture mirror/rotation act on finite coordinates.
fn aperture_outline_points(
    aperture: &Aperture,
    unit_scale: f64,
    aperture_transform: ApertureTransform,
) -> Result<Vec<Coord<f64>>, IoError> {
    let points = match aperture {
        Aperture::Circle(circle) => {
            let radius = positive(
                aperture_transform.stroke_half(circle.diameter * unit_scale)?,
                "circle stroke radius",
            )?;
            circle_points(radius, 64)
        },
        Aperture::Rectangle(rect) => {
            let hw = positive(
                aperture_transform.stroke_half(rect.x * unit_scale)?,
                "rectangular stroke half-width",
            )?;
            let hh = positive(
                aperture_transform.stroke_half(rect.y * unit_scale)?,
                "rectangular stroke half-height",
            )?;
            vec![
                Coord { x: -hw, y: -hh },
                Coord { x: hw, y: -hh },
                Coord { x: hw, y: hh },
                Coord { x: -hw, y: hh },
            ]
        },
        Aperture::Obround(rect) => {
            let width = positive(
                aperture_transform.scale_length(rect.x * unit_scale)?,
                "obround stroke width",
            )?;
            let height = positive(
                aperture_transform.scale_length(rect.y * unit_scale)?,
                "obround stroke height",
            )?;
            rounded_rect_points(
                width,
                height,
                scaled_value(width.min(height), 0.5, "stroke half dimension")?,
                16,
            )
        },
        Aperture::Polygon(polygon) => {
            if polygon.vertices < 3 {
                return Err(IoError::MalformedInput(
                    "Gerber polygon aperture requires at least three vertices".into(),
                ));
            }
            let radius = positive(
                aperture_transform.stroke_half(polygon.diameter * unit_scale)?,
                "polygon stroke radius",
            )?;
            let rotation = polygon.rotation.unwrap_or(0.0).to_radians();
            (0..polygon.vertices)
                .map(|i| {
                    let theta = std::f64::consts::TAU * f64::from(i)
                        / f64::from(polygon.vertices)
                        + rotation;
                    origin_circle_coord(radius, theta)
                })
                .collect()
        },
        Aperture::Macro(..) => {
            return Err(IoError::Unsupported {
                format: "Gerber",
                detail: "aperture macro strokes are not supported".into(),
            });
        },
    };

    Ok(points
        .into_iter()
        .map(|point| apply_aperture_transform_to_coord(point, aperture_transform))
        .collect())
}

/// Directed sweep class determined on the source grid before image rounding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ArcExtent {
    /// Nonzero sweep shorter than a half turn.
    Minor,
    /// Opposite nonzero radial directions.
    Half,
    /// Sweep longer than a half turn and shorter than a full turn.
    Major,
    /// Identical endpoints at a nonzero radius.
    Full,
}

/// Classifies the directed arc from exact grid displacements. The strict
/// orientation uses the center, start and end translated by minus the start.
/// Collinear endpoints must lie on opposite rays unless they coincide.
/// This check is independent of the later finite radius allowance.
fn arc_extent(
    start: Coord<i128>,
    end: Coord<i128>,
    offset: Coord<i128>,
    clockwise: bool,
) -> Result<ArcExtent, IoError> {
    if offset.x == 0 && offset.y == 0 {
        return Err(IoError::MalformedInput(
            "Gerber circular interpolation requires a finite non-zero center offset".into(),
        ));
    }
    if start == end {
        return Ok(ArcExtent::Full);
    }
    let dx = end.x - start.x;
    let dy = end.y - start.y;
    let sign = hyperlimit::orient2(
        &hyperlimit::Point2::new(offset.x.into(), offset.y.into()),
        &hyperlimit::Point2::new(Real::zero(), Real::zero()),
        &hyperlimit::Point2::new(dx.into(), dy.into()),
        crate::PREDICATE_POLICY,
    )
    .value()
    .ok_or_else(|| IoError::Geometry {
        format: "Gerber",
        detail: "source arc orientation is indeterminate".into(),
    })?;
    if sign == hyperlimit::Sign::Zero {
        if (dx - offset.x).signum() != offset.x.signum()
            || (dy - offset.y).signum() != offset.y.signum()
        {
            return Err(IoError::MalformedInput(
                "Gerber circular interpolation endpoints do not share one center radius"
                    .into(),
            ));
        }
        return Ok(ArcExtent::Half);
    }
    Ok(if (sign == hyperlimit::Sign::Negative) == clockwise {
        ArcExtent::Minor
    } else {
        ArcExtent::Major
    })
}

/// Checks the projected radii against the binary64 allowance and resolves
/// image-space angular travel. Refuses collapsed radii or a change of sweep
/// class. The allowance cannot certify that decimal points share a circle.
fn circular_interpolation(
    start: Coord<f64>,
    end: Coord<f64>,
    offset: Coord<f64>,
    clockwise: bool,
    extent: ArcExtent,
) -> Result<CircularInterpolation, IoError> {
    let projection_error = |field| IoError::UnrepresentableCoordinate {
        format: "Gerber",
        field,
        target: "f64",
    };
    let full_circle = extent == ArcExtent::Full;
    if full_circle != (start == end) {
        return Err(projection_error("circular interpolation endpoints"));
    }
    let center = Coord {
        x: start.x + offset.x,
        y: start.y + offset.y,
    };
    let radius = (start.x - center.x).hypot(start.y - center.y);
    let end_radius = (end.x - center.x).hypot(end.y - center.y);
    if !radius.is_finite() || radius <= 0.0 || !end_radius.is_finite() || end_radius <= 0.0 {
        return Err(projection_error("circular interpolation radius"));
    }
    let radius_scale = radius.max(end_radius).max(1.0);
    // Finite-coordinate admission allowance, scaled to the observed radii.
    // This heuristic does not prove that the original decimal endpoints share
    // a circle, nor is it retained as a source-fidelity or topology certificate.
    let radius_roundoff_bound = 32.0 * f64::EPSILON * radius_scale;
    if (end_radius - radius).abs() > radius_roundoff_bound {
        return Err(IoError::MalformedInput(
            "Gerber circular interpolation endpoints do not share one center radius".into(),
        ));
    }

    let start_angle = (start.y - center.y).atan2(start.x - center.x);
    let direction = if clockwise { -1.0 } else { 1.0 };
    let sweep = match extent {
        ArcExtent::Full => direction * std::f64::consts::TAU,
        ArcExtent::Half => direction * std::f64::consts::PI,
        ArcExtent::Minor | ArcExtent::Major => {
            let end_angle = (end.y - center.y).atan2(end.x - center.x);
            let sweep = directed_sweep(start_angle, end_angle, clockwise);
            let magnitude = sweep.abs();
            let preserved = if extent == ArcExtent::Minor {
                magnitude > 0.0 && magnitude < std::f64::consts::PI
            } else {
                magnitude > std::f64::consts::PI && magnitude < std::f64::consts::TAU
            };
            if !preserved {
                return Err(projection_error("circular interpolation sweep"));
            }
            sweep
        },
    };
    Ok(CircularInterpolation {
        center,
        radius,
        start_angle,
        sweep,
        full_circle,
    })
}

/// Adjusts a difference of polar angles by one turn to follow the requested
/// direction. Equal angles yield a full turn, which a partial command must reject.
fn directed_sweep(start_angle: f64, end_angle: f64, clockwise: bool) -> f64 {
    let mut sweep = end_angle - start_angle;
    if clockwise && sweep >= 0.0 {
        sweep -= std::f64::consts::TAU;
    } else if !clockwise && sweep <= 0.0 {
        sweep += std::f64::consts::TAU;
    }
    sweep
}

/// Samples a directed arc, including both trigonometrically evaluated endpoints.
/// Adjusts a conflicting sweep sign by one full turn and uses at least
/// `min_segments`, otherwise enough segments for a nominal pi/24 angular step.
/// Callers supply finite geometry and positive minimum counts; there is no
/// adaptive distance bound or allocation/work budget here.
fn arc_points(
    center: Coord<f64>,
    radius: f64,
    start_angle: f64,
    end_angle: f64,
    clockwise: bool,
    min_segments: usize,
) -> Vec<Coord<f64>> {
    let sweep = directed_sweep(start_angle, end_angle, clockwise);
    arc_samples(center, radius, start_angle, sweep, min_segments).collect()
}

/// Yields both endpoints and equally spaced angular samples for a signed sweep.
/// Callers supply a finite arc and a positive minimum chord count. The nominal
/// π/24 step limits angular spacing only. Region contours discard both computed
/// endpoints while aperture boundaries can consume them.
fn arc_samples(
    center: Coord<f64>,
    radius: f64,
    start_angle: f64,
    sweep: f64,
    min_segments: usize,
) -> impl ExactSizeIterator<Item = Coord<f64>> {
    let segments =
        ((sweep.abs() / (std::f64::consts::PI / 24.0)).ceil() as usize).max(min_segments);
    (0..segments + 1).map(move |i| {
        let angle = start_angle + sweep * (i as f64) / (segments as f64);
        coord_on_circle(center, radius, angle)
    })
}

/// Returns an unclosed binary64 circle sample with `segments` equally spaced angles.
/// Zero segments yields an empty vector; radius/finiteness are caller responsibilities.
fn circle_points(radius: f64, segments: usize) -> Vec<Coord<f64>> {
    (0..segments)
        .map(|i| {
            let theta = std::f64::consts::TAU * (i as f64) / (segments as f64);
            origin_circle_coord(radius, theta)
        })
        .collect()
}

/// Adds a finite center to origin-centered circle samples using binary64 arithmetic.
fn translated_circle_points(
    center: Coord<f64>,
    radius: f64,
    segments: usize,
) -> Vec<Coord<f64>> {
    circle_points(radius, segments)
        .into_iter()
        .map(|point| Coord {
            x: point.x + center.x,
            y: point.y + center.y,
        })
        .collect()
}

/// Samples a centered rounded rectangle, clamping radius to half either dimension.
/// Nonpositive radius yields four sharp corners. Otherwise each quarter includes
/// both endpoints, retaining possible duplicates; callers must provide a positive
/// segment count and valid dimensions. No analytic error bound is computed.
fn rounded_rect_points(
    width: f64,
    height: f64,
    radius: f64,
    corner_segments: usize,
) -> Vec<Coord<f64>> {
    let radius = radius.min(width * 0.5).min(height * 0.5);
    if radius <= 0.0 {
        let hw = width * 0.5;
        let hh = height * 0.5;
        return vec![
            Coord { x: -hw, y: -hh },
            Coord { x: hw, y: -hh },
            Coord { x: hw, y: hh },
            Coord { x: -hw, y: hh },
        ];
    }

    let centers = [
        (width * 0.5 - radius, height * 0.5 - radius, 0.0),
        (
            -width * 0.5 + radius,
            height * 0.5 - radius,
            std::f64::consts::PI * 0.5,
        ),
        (
            -width * 0.5 + radius,
            -height * 0.5 + radius,
            std::f64::consts::PI,
        ),
        (
            width * 0.5 - radius,
            -height * 0.5 + radius,
            std::f64::consts::PI * 1.5,
        ),
    ];
    centers
        .into_iter()
        .flat_map(|(cx, cy, start)| {
            (0..=corner_segments).map(move |i| {
                let theta = start
                    + (std::f64::consts::PI * 0.5) * (i as f64) / (corner_segments as f64);
                coord_on_circle(Coord { x: cx, y: cy }, radius, theta)
            })
        })
        .collect()
}

/// Closes the stroke polygon and requires three noncollinear samples before
/// native contour and topology validation. Certainty covers decisions on
/// the promoted polygon. Native failures retain only diagnostic text.
fn polygon_from_coords(
    mut points: Vec<Coord<f64>>,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    if points.first() != points.last() {
        points.push(points[0]);
    }
    let points = points
        .into_iter()
        .map(|coord| [coord.x, coord.y])
        .collect::<Vec<_>>();
    require_planar_span(&points)?;
    let contour = Contour2::from_finite_ring(&points).map_err(|error| IoError::Geometry {
        format: "Gerber",
        detail: format!("invalid finite contour: {error}"),
    })?;
    decisions
        .exact_curve(|| CurveRegion2::try_from_native_material_contours(vec![contour]))
        .map_err(|error| IoError::Geometry {
            format: "Gerber",
            detail: error.to_string(),
        })
}

/// Copies the local XY record into the finite contour boundary's array layout.
const fn point_from_coord(coord: Coord<f64>) -> [f64; 2] {
    [coord.x, coord.y]
}

/// Reserve the complete destination range before appending copies in
/// X-major/Y-minor order. Multiply the exact millimeter pitch by each
/// integer index and consume every translation receipt. Without a grid
/// move the original into the destination. Count or inline byte overflow
/// and failed vector growth are typed. Total geometric work is unbounded.
fn append_copies(
    output: &mut Vec<CurveRegion2>,
    curve: CurveRegion2,
    step_repeat: Option<&StepRepeatState>,
    decisions: &GeometryDecisions,
) -> Result<(), IoError> {
    let Some(step_repeat) = step_repeat else {
        crate::solid::reserve_additional(output, 1).map_err(gerber_construction)?;
        output.push(curve);
        return Ok(());
    };

    let repeat_x =
        usize::try_from(step_repeat.repeat_x).map_err(|_| IoError::SizeOverflow {
            format: "Gerber",
            limit: "step-repeat x count",
        })?;
    let repeat_y =
        usize::try_from(step_repeat.repeat_y).map_err(|_| IoError::SizeOverflow {
            format: "Gerber",
            limit: "step-repeat y count",
        })?;
    let count = repeat_x.checked_mul(repeat_y).ok_or(IoError::SizeOverflow {
        format: "Gerber",
        limit: "step-repeat instance count",
    })?;
    crate::solid::reserve_additional(output, count).map_err(gerber_construction)?;
    for x in 0..step_repeat.repeat_x {
        let dx = Real::from(x) * &step_repeat.distance_x;
        for y in 0..step_repeat.repeat_y {
            let dy = Real::from(y) * &step_repeat.distance_y;
            let copy = curve::translated_with_context(
                &curve,
                dx.clone(),
                dy,
                GeometryContext::new(decisions.predicate_policy()),
            )
            .map_err(gerber_construction)?;
            output.push(decisions.consume_geometry(copy));
        }
    }
    Ok(())
}

/// Applies native aperture mirroring followed by rotation, retaining policy receipts.
/// Uniform aperture scale has already been applied to dimensions and is not repeated.
fn apply_aperture_transform(
    curve: CurveRegion2,
    aperture_transform: ApertureTransform,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    let (sx, sy) = match aperture_transform.mirroring {
        Mirroring::None => (1.0, 1.0),
        Mirroring::X => (-1.0, 1.0),
        Mirroring::Y => (1.0, -1.0),
        Mirroring::XY => (-1.0, -1.0),
    };
    let scaled = curve::scaled_with_context(
        &curve,
        required_real(sx, "aperture mirror x")?,
        required_real(sy, "aperture mirror y")?,
        GeometryContext::new(decisions.predicate_policy()),
    )
    .map(|outcome| decisions.consume_geometry(outcome))
    .map_err(|error| IoError::Construction {
        format: "Gerber",
        source: error,
    })?;
    curve::rotated_with_context(
        &scaled,
        required_real(aperture_transform.rotation.rotation, "aperture rotation")?,
        GeometryContext::new(decisions.predicate_policy()),
    )
    .map(|outcome| decisions.consume_geometry(outcome))
    .map_err(|error| IoError::Construction {
        format: "Gerber",
        source: error,
    })
}

/// Mirrors then rotates a sampled aperture point in binary64; dimensions already include scale.
fn apply_aperture_transform_to_coord(
    point: Coord<f64>,
    aperture_transform: ApertureTransform,
) -> Coord<f64> {
    let mut point = point;
    match aperture_transform.mirroring {
        Mirroring::None => {},
        Mirroring::X => point.x = -point.x,
        Mirroring::Y => point.y = -point.y,
        Mirroring::XY => {
            point.x = -point.x;
            point.y = -point.y;
        },
    }
    rotate_coord(point, aperture_transform.rotation.rotation)
}

/// Rotates a finite point using binary64 degree conversion and trigonometry.
/// Even quadrant angles use this numerical path; no exact-axis shortcut or validation occurs.
fn rotate_coord(point: Coord<f64>, degrees: f64) -> Coord<f64> {
    let radians = degrees.to_radians();
    let (sin, cos) = radians.sin_cos();
    let x = point.x * cos - point.y * sin;
    let y = point.x * sin + point.y * cos;
    Coord { x, y }
}

/// Builds an Andrew monotone-chain hull with exact promotion of finite turn inputs.
/// Sorts lexicographically, removes exact duplicate coordinates and discards
/// non-left turns, including collinear interiors. At most three distinct inputs
/// return directly without turn validation; native contour admission follows later.
fn convex_hull(mut points: Vec<Coord<f64>>) -> Result<Vec<Coord<f64>>, IoError> {
    // Andrew's monotone-chain hull keeps the finite Gerber aperture sweep
    // bounded, while turn classification is delegated to the shared hyperreal
    // orientation predicate. See Andrew, "Another Efficient Algorithm for
    // Convex Hulls in Two Dimensions," Information Processing Letters 9(5),
    // 1979, and Yap, "Towards Exact Geometric Computation," Computational
    // Geometry 7(1-2), 1997 (<https://doi.org/10.1016/0925-7721(95)00040-2>).
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then_with(|| a.y.total_cmp(&b.y)));
    points.dedup();

    if points.len() <= 3 {
        return Ok(points);
    }

    let mut lower = Vec::new();
    for point in &points {
        while lower.len() >= 2
            && !is_left_turn(lower[lower.len() - 2], lower[lower.len() - 1], *point)?
        {
            lower.pop();
        }
        lower.push(*point);
    }

    let mut upper = Vec::new();
    for point in points.iter().rev() {
        while upper.len() >= 2
            && !is_left_turn(upper[upper.len() - 2], upper[upper.len() - 1], *point)?
        {
            upper.pop();
        }
        upper.push(*point);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);
    Ok(lower)
}

/// Keeps only strictly positive turns in the aperture hull.
fn is_left_turn(origin: Coord<f64>, a: Coord<f64>, b: Coord<f64>) -> Result<bool, IoError> {
    Ok(finite_turn(
        point_from_coord(origin),
        point_from_coord(a),
        point_from_coord(b),
    )? == hyperlimit::Sign::Positive)
}

/// Classifies three finite samples under the strict policy after exact dyadic
/// promotion. Failed projection or an undecided sign aborts the import.
fn finite_turn(
    origin: [f64; 2],
    a: [f64; 2],
    b: [f64; 2],
) -> Result<hyperlimit::Sign, IoError> {
    let point = |[x, y]: [f64; 2]| {
        Ok::<_, IoError>(hyperlimit::Point2::new(
            required_real(x, "boundary x")?,
            required_real(y, "boundary y")?,
        ))
    };
    hyperlimit::orient2(
        &point(origin)?,
        &point(a)?,
        &point(b)?,
        crate::PREDICATE_POLICY,
    )
    .value()
    .ok_or_else(|| IoError::Geometry {
        format: "Gerber",
        detail: "boundary orientation is indeterminate".into(),
    })
}

/// Rejects a sampled arc or aperture sweep reduced to a point or a line.
/// Tests against the first distinct pair until a noncollinear point appears.
/// A successful test gives no area, winding or topology guarantee.
fn require_planar_span(points: &[[f64; 2]]) -> Result<(), IoError> {
    let mut points = points.iter().copied();
    if let Some(origin) = points.next()
        && let Some(a) = points.find(|p| *p != origin)
    {
        for b in points {
            if finite_turn(origin, a, b)? != hyperlimit::Sign::Zero {
                return Ok(());
            }
        }
    }
    Err(IoError::UnrepresentableCoordinate {
        format: "Gerber",
        field: "sampled boundary",
        target: "f64",
    })
}

/// Returns the binary64 millimeter conversion factor (one or the literal `25.4`).
/// The inch factor is not represented here as the exact rational 127/5.
const fn unit_scale(unit: Unit) -> f64 {
    match unit {
        Unit::Millimeters => 1.0,
        Unit::Inches => 25.4,
    }
}
