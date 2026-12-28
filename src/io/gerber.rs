//! Gerber (RS-274X) input and output for native 2D curve geometry.
//!
//! The implementation uses `gerber-types` for code generation and `gerber_parser`
//! for parsing. Region contours and supported aperture exposures become filled
//! Hypercurve regions; line/path return channels are currently empty. Coordinates
//! and image transforms pass through binary64, and curved boundaries use sampled
//! polygons. Predicate certification concerns those constructed regions, not exact
//! analytic Gerber artwork or fidelity through export quantization.

use crate::curve;
use crate::{GeometryContext, GeometryOutcome, context::GeometryDecisions};
use gerber_types::{
    Aperture, ApertureDefinition, AxisSelect, Circle, Command, CommentContent,
    CoordinateFormat, CoordinateMode, CoordinateNumber, CoordinateOffset, Coordinates, DCode,
    ExtendedCode, FunctionCode, GCode, GerberCode, ImageMirroring, ImageOffset, ImagePolarity,
    ImageRotation, ImageScaling, InterpolationMode, MCode, Mirroring, Operation, Polarity,
    Rectangular, Rotation, Scaling, StepAndRepeat, Unit, ZeroOmission,
};
use hypercurve::{
    Contour2, CurveRegion2, CurveString2, FillRule, FiniteProjectionOptions,
    FiniteRegionProfile2,
};
use hyperlattice::Real;
use std::cmp::Ordering;
use std::collections::HashMap;
use std::convert::TryFrom;
use std::fmt::Debug;
use std::io::{BufReader, Cursor};
use std::panic::{AssertUnwindSafe, catch_unwind};

use super::IoError;

/// Local XY record used for file coordinates, finite sampling and serialization.
/// The generic container does not enforce finiteness; consumers validate values
/// before native promotion. It carries no independent topology or source evidence.
#[derive(Clone, Copy, Debug, PartialEq)]
struct GerberCoord<T> {
    /// Horizontal component in the consumer's current coordinate frame/units.
    x: T,
    /// Vertical component in the consumer's current coordinate frame/units.
    y: T,
}

/// Short local spelling for the format-boundary coordinate record.
type Coord<T> = GerberCoord<T>;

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
    /// Use the dependency's supported integer/decimal digit limits. Defaults to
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
/// Requires declared units and a parser-clean document. Source coordinates,
/// image transforms and interpolation geometry use binary64 in millimeters.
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
/// step-repeat. Clear exposure subtracts from preceding dark material. Aperture
/// holes are applied to flashes but ignored for nonzero-length strokes. Aperture
/// macros/blocks, negative unbounded image polarity, non-circular curved strokes
/// and partial circular strokes reaching the interpolation center fail explicitly.
/// Quadrant-mode commands are ignored; offsets use the direct signed-center rule.
/// Image transforms act on positions/arc offsets, not the complete aperture shape;
/// non-uniform image scaling is rejected for circular interpolation.
///
/// Native composition uses the selected policy; finite hull/orientation helpers
/// use the crate's strict policy. Empty accumulated material can succeed. Both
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
/// Runs UTF-8 preflight, catches parser unwinding and applies a fully parsed command stream.
/// Parser diagnostics reject the entire document; no partial parse is adopted.
/// Declared units initialize state, which must finish outside region/repeat blocks.
fn parse_gerber(
    gerber_data: &[u8],
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    preflight_gerber_input(gerber_data)?;

    let reader = BufReader::new(Cursor::new(gerber_data));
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
    let mut state = ImportState::new(units, decisions);
    for command in doc.commands() {
        state.apply_command(command, &doc.apertures)?;
    }

    state.finish()
}

/// Rejects non-UTF-8 bytes before invoking the external parser; does not validate syntax.
fn preflight_gerber_input(gerber_data: &[u8]) -> Result<(), IoError> {
    std::str::from_utf8(gerber_data)
        .map_err(|error| IoError::GerberParsing(format!("Invalid UTF-8: {error}")))?;
    Ok(())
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
/// The locked serializer converts finite coordinates to integer millionths of
/// the output unit by binary64 multiplication and truncation, then rounds again
/// if the chosen format has fewer than six fractional digits. Consecutive equal
/// intermediate coordinates are omitted; no post-quantization topology or
/// noncollapse check is performed. Native projection certainty does not certify
/// the original region survived these later encoding steps. Exact definitions
/// and source evidence are not serialized. Options are not comprehensively
/// prevalidated here; raw invalid digit counts can fail or panic in dependency arithmetic.
pub fn export_gerber_with_options_and_context(
    region: &CurveRegion2,
    options: GerberExportOptions,
    context: GeometryContext,
) -> Result<GeometryOutcome<Vec<u8>>, IoError> {
    let decisions = GeometryDecisions::new(context);

    if options.coordinate_format.coordinate_mode != CoordinateMode::Absolute {
        return Err(IoError::Unsupported {
            format: "Gerber",
            detail: "incremental-coordinate export is not supported".into(),
        });
    }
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
            FiniteProjectionOptions::try_new(1e-3).map_err(|error| IoError::Geometry {
                format: "Gerber",
                detail: format!("invalid projection configuration: {error}"),
            })?;
        let region_profiles = decisions
            .exact_curve(|| region.project_to_finite_profiles(&projection_options))
            .map_err(|error| IoError::Geometry {
                format: "Gerber",
                detail: format!("native region projection failed: {error}"),
            })?;
        {
            emit_region_profiles(&region_profiles, &mut commands, options)?;
        }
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
    /// Binary64 conversion from current file units to millimeters.
    unit_scale: f64,
    /// Absolute versus incremental interpretation of supplied coordinates.
    coordinate_mode: CoordinateMode,
    /// Modal point in millimeters before the image transform.
    source_current: Coord<f64>,
    /// Resolved image-space pen position at the last move, interpolation or flash.
    current: Coord<f64>,
    /// Selected D-code, resolved against the parser's aperture table when used.
    selected_aperture: Option<i32>,
    /// Linear or oriented circular interpolation mode.
    interpolation_mode: InterpolationMode,
    /// Dark union or clear subtraction applied to each completed exposure.
    polarity: Polarity,
    /// Modal aperture-local mirror, scale and rotation settings.
    aperture_transform: ApertureTransform,
    /// Modal image mapping for coordinates and circular offsets.
    image_transform: ImageTransform,
    /// Optional grid of copies, whose spacing is fixed in millimeters when opened.
    step_repeat: Option<StepRepeatState>,
    /// Active region-contour accumulator, if region mode is open.
    region: Option<RegionBuilder>,
}

impl<'a> ImportState<'a> {
    /// Starts with empty material, origin coordinates, dark/linear/absolute modes and identity transforms.
    fn new(unit: Unit, decisions: &'a GeometryDecisions) -> Self {
        Self {
            decisions,
            curve: CurveRegion2::empty(),
            pending_dark: Vec::new(),
            unit_scale: unit_scale(unit),
            coordinate_mode: CoordinateMode::Absolute,
            source_current: Coord { x: 0.0, y: 0.0 },
            current: Coord { x: 0.0, y: 0.0 },
            selected_aperture: None,
            interpolation_mode: InterpolationMode::Linear,
            polarity: Polarity::Dark,
            aperture_transform: ApertureTransform::default(),
            image_transform: ImageTransform::default(),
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
        self.flush_pending_dark()?;
        Ok(self.curve)
    }

    /// Updates modal state or executes one command in document order.
    /// Region closure constructs and applies an exposure. Metadata, definitions
    /// already held by the parser, quadrant modes and EOF are ignored here; EOF
    /// does not itself terminate this command loop. Image-setting changes do not
    /// retroactively transform stored positions or earlier exposures.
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
                self.unit_scale = unit_scale(*unit);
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
                self.image_transform.offset = *offset;
            },
            Command::ExtendedCode(ExtendedCode::ScaleImage(scaling)) => {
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
            Command::ExtendedCode(
                ExtendedCode::ApertureDefinition(_)
                | ExtendedCode::ApertureMacro(_)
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
                    self.region = Some(RegionBuilder::new());
                } else {
                    let region = self.region.take().ok_or_else(|| {
                        IoError::MalformedInput(
                            "Gerber region mode was closed while not active".into(),
                        )
                    })?;
                    let curve = region.into_curve(self.decisions)?;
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
                self.unit_scale = unit_scale(*unit);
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

    /// Opens/closes one nonnested repeat grid, validating positive counts and finite scaled spacing.
    /// Zero/negative spacing is allowed. Image transforms do not remap these grid offsets.
    fn apply_step_repeat(&mut self, step_repeat: &StepAndRepeat) -> Result<(), IoError> {
        self.step_repeat = match *step_repeat {
            StepAndRepeat::Open {
                repeat_x,
                repeat_y,
                distance_x,
                distance_y,
            } => {
                if self.step_repeat.is_some() {
                    return Err(IoError::MalformedInput(
                        "Gerber step-repeat was opened while already active".into(),
                    ));
                }
                let distance_x = distance_x * self.unit_scale;
                let distance_y = distance_y * self.unit_scale;
                if repeat_x == 0
                    || repeat_y == 0
                    || !distance_x.is_finite()
                    || !distance_y.is_finite()
                {
                    return Err(IoError::MalformedInput(
                        "Gerber step-repeat requires positive counts and finite distances"
                            .into(),
                    ));
                }
                Some(StepRepeatState {
                    repeat_x,
                    repeat_y,
                    distance_x,
                    distance_y,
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

    /// Expands the current repeat grid and queues dark copies or subtracts clear copies in order.
    /// Clear exposure first flushes pending dark material; native failures become geometry text.
    fn apply_polarity(&mut self, curve: CurveRegion2) -> Result<(), IoError> {
        let curves = repeat_curves(curve, self.step_repeat, self.decisions)?;
        for curve in curves {
            match self.polarity {
                Polarity::Dark => self.pending_dark.push(curve),
                Polarity::Clear => {
                    self.flush_pending_dark()?;
                    self.curve = self
                        .decisions
                        .exact_curve(|| {
                            self.curve
                                .boolean_region(&curve, hypercurve::BooleanOp::Difference)
                        })
                        .map_err(|error| IoError::Geometry {
                            format: "Gerber",
                            detail: error.to_string(),
                        })?;
                },
            }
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
            let mut next = Vec::with_capacity(level.len().div_ceil(2));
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
                        .map_err(|error| IoError::Geometry {
                            format: "Gerber",
                            detail: error.to_string(),
                        })?,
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
                .map_err(|error| IoError::Geometry {
                    format: "Gerber",
                    detail: error.to_string(),
                })?
        };
        Ok(())
    }

    /// Executes a move, interpolation or flash using current coordinate/image/aperture modes.
    /// Missing circular offsets fall back to a line. Region interpolation keeps
    /// the resolved endpoint as both contour vertex and pen position, with no
    /// aperture required. Outside regions, strokes require a selected aperture
    /// with a definition. Flashes also apply inside regions, independently of
    /// the contour accumulator. Errors abort the import before publication.
    fn apply_operation(
        &mut self,
        operation: &Operation,
        apertures: &HashMap<i32, Aperture>,
    ) -> Result<(), IoError> {
        match operation {
            Operation::Move(coords) => {
                if let Some(coords) = coords {
                    (self.source_current, self.current) = resolve_coordinates(
                        coords,
                        self.source_current,
                        self.unit_scale,
                        self.coordinate_mode,
                        self.image_transform,
                    );
                }
                if let Some(region) = &mut self.region {
                    region.move_to(self.current)?;
                }
            },
            Operation::Interpolate(coords, offset) => {
                let (source_target, target) = coords
                    .as_ref()
                    .map(|coords| {
                        resolve_coordinates(
                            coords,
                            self.source_current,
                            self.unit_scale,
                            self.coordinate_mode,
                            self.image_transform,
                        )
                    })
                    .unwrap_or((self.source_current, self.current));

                let arc = match (self.interpolation_mode, offset) {
                    (InterpolationMode::Linear, _) | (_, None) => None,
                    (
                        InterpolationMode::ClockwiseCircular
                        | InterpolationMode::CounterclockwiseCircular,
                        Some(offset),
                    ) => {
                        if !self.image_transform.preserves_circles() {
                            return Err(IoError::Unsupported {
                                format: "Gerber",
                                detail:
                                    "circular interpolation under non-uniform image scaling"
                                        .into(),
                            });
                        }
                        let orientation_reversed = self
                            .image_transform
                            .reverses_orientation()
                            .ok_or_else(|| IoError::Geometry {
                                format: "Gerber",
                                detail: "image-transform orientation is indeterminate".into(),
                            })?;
                        Some(circular_interpolation(
                            self.current,
                            target,
                            resolve_offset(offset, self.unit_scale, self.image_transform),
                            self.interpolation_mode,
                            orientation_reversed,
                        )?)
                    },
                };

                if let Some(region) = &mut self.region {
                    region.interpolate(self.current, target, arc.as_ref());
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
                            self.unit_scale,
                            self.aperture_transform,
                            self.decisions,
                        )?,
                        None => trace_to_curve(
                            aperture,
                            self.current,
                            target,
                            self.unit_scale,
                            self.aperture_transform,
                            self.decisions,
                        )?,
                    };
                    self.apply_polarity(curve)?;
                }
                (self.source_current, self.current) = (source_target, target);
            },
            Operation::Flash(coords) => {
                if let Some(coords) = coords {
                    (self.source_current, self.current) = resolve_coordinates(
                        coords,
                        self.source_current,
                        self.unit_scale,
                        self.coordinate_mode,
                        self.image_transform,
                    );
                }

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
                let curve = flash_to_curve(
                    aperture,
                    self.current,
                    self.unit_scale,
                    self.aperture_transform,
                    self.decisions,
                )?;
                self.apply_polarity(curve)?;
            },
        }

        Ok(())
    }
}

/// Finite polyline contours collected during a G36/G37 region block.
struct RegionBuilder {
    /// Active contour, possibly not yet explicitly closed.
    current_ring: Vec<[f64; 2]>,
    /// Completed explicitly closed contours awaiting EvenOdd native admission.
    rings: Vec<Vec<[f64; 2]>>,
}

/// Validated repeat counts and finite spacing captured when a step-repeat block opens.
#[derive(Clone, Copy, Debug)]
struct StepRepeatState {
    /// Number of copies along X, including the zero-offset copy.
    repeat_x: u32,
    /// Number of copies along Y, including the zero-offset copy.
    repeat_y: u32,
    /// Millimeter X spacing, before multiplication by the instance index.
    distance_x: f64,
    /// Millimeter Y spacing, before multiplication by the instance index.
    distance_y: f64,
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
    /// Discrete counterclockwise image rotation, evaluated through binary64 trigonometry.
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
    /// Whether start/end binary64 coordinates compare exactly equal.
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

impl RegionBuilder {
    /// Starts without a contour or completed rings.
    const fn new() -> Self {
        Self {
            current_ring: Vec::new(),
            rings: Vec::new(),
        }
    }

    /// Finishes the prior ring before starting a new one at the supplied finite point.
    fn move_to(&mut self, point: Coord<f64>) -> Result<(), IoError> {
        self.finish_ring()?;
        self.current_ring.push(point_from_coord(point));
        Ok(())
    }

    /// Seeds an empty ring from the pen and appends one line or sampled arc.
    /// Only interior vertices use trigonometry. Keeping the resolved end closes
    /// full turns at their start and preserves the joint with the next command.
    fn interpolate(
        &mut self,
        start: Coord<f64>,
        end: Coord<f64>,
        arc: Option<&CircularInterpolation>,
    ) {
        if self.current_ring.is_empty() {
            self.current_ring.push(point_from_coord(start));
        }
        if let Some(arc) = arc {
            let samples = arc_samples(arc.center, arc.radius, arc.start_angle, arc.sweep, 32);
            let interior = samples.len() - 2;
            self.current_ring
                .extend(samples.skip(1).take(interior).map(point_from_coord));
        }
        self.current_ring.push(point_from_coord(end));
    }

    /// Moves a nonempty ring to completed storage after requiring three stored entries.
    /// Closes by exact binary64 endpoint equality; distinct-point/nondegeneracy
    /// checks are left to native contour admission, and an absent ring is a no-op.
    fn finish_ring(&mut self) -> Result<(), IoError> {
        if self.current_ring.is_empty() {
            return Ok(());
        }
        if self.current_ring.len() < 3 {
            return Err(IoError::MalformedInput(
                "Gerber region contour has fewer than three points".into(),
            ));
        }

        if self.current_ring.first() != self.current_ring.last() {
            let first = self.current_ring[0];
            self.current_ring.push(first);
        }

        self.rings.push(std::mem::take(&mut self.current_ring));
        Ok(())
    }

    /// Promotes closed finite contours and admits their EvenOdd filled region under the selected policy.
    /// Requires at least one ring. Native contour/arrangement failures remain text;
    /// exactness after promotion is relative to the finite contour coordinates.
    fn into_curve(mut self, decisions: &GeometryDecisions) -> Result<CurveRegion2, IoError> {
        self.finish_ring()?;

        let mut rings = self.rings;
        if rings.is_empty() {
            return Err(IoError::MalformedInput(
                "Gerber region contains no valid closed contours".into(),
            ));
        }
        let contours = rings
            .drain(..)
            .map(|ring| {
                Contour2::from_finite_ring(&ring).map_err(|error| IoError::Geometry {
                    format: "Gerber",
                    detail: format!("invalid region contour: {error}"),
                })
            })
            .collect::<Result<Vec<_>, _>>()?;
        let region = decisions
            .exact_curve(|| {
                CurveRegion2::try_from_native_boundary_contours(&contours, FillRule::EvenOdd)
            })
            .map_err(|error| IoError::Geometry {
                format: "Gerber",
                detail: error.to_string(),
            })?;
        Ok(region)
    }
}

/// Emits each native profile's material and owned holes in one G36/G37 block.
/// Ownership comes from the supplied profiles; this adapter does not reclassify
/// nesting. An error can leave partial commands, discarded by the outer exporter.
fn emit_region_profiles(
    profiles: &[FiniteRegionProfile2],
    commands: &mut Vec<Command>,
    options: GerberExportOptions,
) -> Result<(), IoError> {
    for profile in profiles {
        commands.push(FunctionCode::GCode(GCode::RegionMode(true)).into());
        emit_point_ring(profile.material().points(), commands, options)?;
        for hole in profile.holes() {
            emit_point_ring(hole.points(), commands, options)?;
        }
        commands.push(FunctionCode::GCode(GCode::RegionMode(false)).into());
    }
    Ok(())
}

/// Emits a nonempty ring as a move followed by linear draws and closure.
/// Removes consecutive equal millionth-unit coordinates before serialization;
/// coarser formatting can collapse further points. Does not require three
/// surviving vertices or validate area/topology after quantization.
fn emit_point_ring(
    ring: &[[f64; 2]],
    commands: &mut Vec<Command>,
    options: GerberExportOptions,
) -> Result<(), IoError> {
    let first = ring.first().ok_or_else(|| IoError::Geometry {
        format: "Gerber",
        detail: "projected region contains an empty contour".into(),
    })?;

    let first_coordinates = gerber_coordinates(
        Coord {
            x: first[0],
            y: first[1],
        },
        options,
    )?;
    commands.push(
        FunctionCode::DCode(DCode::Operation(Operation::Move(Some(
            first_coordinates.clone(),
        ))))
        .into(),
    );

    let mut previous_coordinates = first_coordinates.clone();
    for point in ring.iter().skip(1) {
        let coordinates = gerber_coordinates(
            Coord {
                x: point[0],
                y: point[1],
            },
            options,
        )?;
        if coordinates == previous_coordinates {
            continue;
        }
        commands.push(
            FunctionCode::DCode(DCode::Operation(Operation::Interpolate(
                Some(coordinates.clone()),
                None,
            )))
            .into(),
        );
        previous_coordinates = coordinates;
    }
    if previous_coordinates != first_coordinates {
        commands.push(
            FunctionCode::DCode(DCode::Operation(Operation::Interpolate(
                Some(first_coordinates),
                None,
            )))
            .into(),
        );
    }

    Ok(())
}

/// Converts X then Y to fixed-point output numbers with the selected format metadata.
fn gerber_coordinates(
    coord: Coord<f64>,
    options: GerberExportOptions,
) -> Result<Coordinates, IoError> {
    let x = export_coordinate_number(coord.x, options)?;
    let y = export_coordinate_number(coord.y, options)?;
    Ok(Coordinates::new(x, y, options.coordinate_format))
}

/// Converts native millimeters to the output unit and validates its fixed-point range.
/// The dependency truncates binary64 values to millionths; later serialization
/// rounds to fewer decimal places when requested. This is a lossy boundary.
fn export_coordinate_number(
    value: f64,
    options: GerberExportOptions,
) -> Result<CoordinateNumber, IoError> {
    let value = match options.unit {
        Unit::Millimeters => value,
        Unit::Inches => value / 25.4,
    };
    Ok(CoordinateNumber::try_from(value)?.validate(&options.coordinate_format)?)
}

/// Resolves modal coordinates to source and image-transformed millimeter positions.
/// Missing absolute axes retain their source value; missing incremental axes
/// contribute zero. Binary64 unit conversion and arithmetic are not validated here.
fn resolve_coordinates(
    coords: &Coordinates,
    source_current: Coord<f64>,
    unit_scale: f64,
    coordinate_mode: CoordinateMode,
    image_transform: ImageTransform,
) -> (Coord<f64>, Coord<f64>) {
    let supplied = Coord {
        x: coords.x.map(|x| f64::from(x) * unit_scale).unwrap_or(0.0),
        y: coords.y.map(|y| f64::from(y) * unit_scale).unwrap_or(0.0),
    };
    let source = match coordinate_mode {
        CoordinateMode::Absolute => Coord {
            x: coords.x.map_or(source_current.x, |_| supplied.x),
            y: coords.y.map_or(source_current.y, |_| supplied.y),
        },
        CoordinateMode::Incremental => Coord {
            x: source_current.x + supplied.x,
            y: source_current.y + supplied.y,
        },
    };
    (source, image_transform.apply_point(source, unit_scale))
}

/// Resolves I/J offsets, defaulting missing axes to zero, then transforms the vector.
/// Unit scaling precedes image scaling/mirroring/rotation; translation is excluded.
fn resolve_offset(
    offset: &CoordinateOffset,
    unit_scale: f64,
    image_transform: ImageTransform,
) -> Coord<f64> {
    let coord = Coord {
        x: offset.x.map(|x| f64::from(x) * unit_scale).unwrap_or(0.0),
        y: offset.y.map(|y| f64::from(y) * unit_scale).unwrap_or(0.0),
    };
    image_transform.apply_vector(coord)
}

impl ImageTransform {
    /// Tests equality of finite absolute scale factors using the crate's strict policy.
    /// Zero scales also compare equal: this is not a nonsingularity certificate.
    fn preserves_circles(self) -> bool {
        let (Ok(a), Ok(b)) = (
            Real::try_from(self.scaling.a.abs()),
            Real::try_from(self.scaling.b.abs()),
        ) else {
            return false;
        };
        hyperlimit::compare_reals(&a, &b, crate::PREDICATE_POLICY).value()
            == Some(Ordering::Equal)
    }

    /// Classifies the binary64 determinant of transformed unit axes with strict decisions.
    /// Returns `None` for failed promotion/decision and false for zero determinant.
    /// The promoted determinant does not recover exact pre-rounding transform data.
    fn reverses_orientation(self) -> Option<bool> {
        let x = self.apply_vector(Coord { x: 1.0, y: 0.0 });
        let y = self.apply_vector(Coord { x: 0.0, y: 1.0 });
        let determinant = Real::try_from(x.x * y.y - x.y * y.x).ok()?;
        hyperlimit::classify_real_sign(&determinant, crate::PREDICATE_POLICY)
            .value()
            .map(|sign| sign == hyperlimit::Sign::Negative)
    }

    /// Applies axis exchange, scale, mirror, rotation, then unit-scaled translation.
    /// Arithmetic is binary64; finiteness is checked by downstream consumers.
    fn apply_point(self, point: Coord<f64>, unit_scale: f64) -> Coord<f64> {
        let mut point = match self.axis_select {
            AxisSelect::AXBY => point,
            AxisSelect::AYBX => Coord {
                x: point.y,
                y: point.x,
            },
        };

        point.x *= self.scaling.a;
        point.y *= self.scaling.b;

        match self.mirroring {
            ImageMirroring::None => {},
            ImageMirroring::A => point.x = -point.x,
            ImageMirroring::B => point.y = -point.y,
            ImageMirroring::AB => {
                point.x = -point.x;
                point.y = -point.y;
            },
        }

        point = rotate_coord(point, image_rotation_degrees(self.rotation));
        point.x += self.offset.a * unit_scale;
        point.y += self.offset.b * unit_scale;
        point
    }

    /// Applies the image's linear part in binary64, excluding its translation.
    fn apply_vector(self, vector: Coord<f64>) -> Coord<f64> {
        let mut vector = match self.axis_select {
            AxisSelect::AXBY => vector,
            AxisSelect::AYBX => Coord {
                x: vector.y,
                y: vector.x,
            },
        };

        vector.x *= self.scaling.a;
        vector.y *= self.scaling.b;

        match self.mirroring {
            ImageMirroring::None => {},
            ImageMirroring::A => vector.x = -vector.x,
            ImageMirroring::B => vector.y = -vector.y,
            ImageMirroring::AB => {
                vector.x = -vector.x;
                vector.y = -vector.y;
            },
        }

        rotate_coord(vector, image_rotation_degrees(self.rotation))
    }
}

/// Constructs one standard aperture exposure, applies aperture settings and places it.
/// Dimensions are unit/scaling-adjusted before native promotion. Circles use 64
/// sides; obround corners use sixteen chords per quarter. Supported aperture
/// holes are subtracted under the selected policy. Polygon hole validation uses
/// the circumdiameter, not a separate proof that the hole fits inside every edge.
/// Macros fail explicitly; native construction outcomes feed the caller's receipt.
fn flash_to_curve(
    aperture: &Aperture,
    center: Coord<f64>,
    unit_scale: f64,
    aperture_transform: ApertureTransform,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    let mut curve = match aperture {
        Aperture::Circle(circle) => {
            let diameter = positive(
                aperture_transform.scale_length(circle.diameter * unit_scale),
                "circle aperture diameter",
            )?;
            let mut curve = curve::circle_with_context(
                required_real(diameter * 0.5, "circle aperture radius")?,
                64,
                GeometryContext::new(decisions.predicate_policy()),
            )
            .map(|outcome| decisions.consume_geometry(outcome))
            .map_err(|error| IoError::Construction {
                format: "Gerber",
                source: error,
            })?;
            if let Some(hole_diameter) = circle.hole_diameter {
                let hole_diameter = positive(
                    aperture_transform.scale_length(hole_diameter * unit_scale),
                    "circle aperture hole diameter",
                )?;
                if hole_diameter >= diameter {
                    return Err(IoError::MalformedInput(
                        "Gerber aperture hole must be smaller than its outer diameter".into(),
                    ));
                }
                curve = add_aperture_hole(
                    curve,
                    curve::circle_with_context(
                        required_real(hole_diameter * 0.5, "circle aperture hole radius")?,
                        64,
                        GeometryContext::new(decisions.predicate_policy()),
                    )
                    .map(|outcome| decisions.consume_geometry(outcome))
                    .map_err(|error| IoError::Construction {
                        format: "Gerber",
                        source: error,
                    })?,
                    decisions,
                )?;
            }
            curve
        },
        Aperture::Rectangle(rect) => {
            aperture_rect_curve(rect, unit_scale, aperture_transform, false, decisions)?
        },
        Aperture::Obround(rect) => {
            aperture_rect_curve(rect, unit_scale, aperture_transform, true, decisions)?
        },
        Aperture::Polygon(polygon) => {
            if polygon.vertices < 3 {
                return Err(IoError::MalformedInput(
                    "Gerber polygon aperture requires at least three vertices".into(),
                ));
            }
            let diameter = positive(
                aperture_transform.scale_length(polygon.diameter * unit_scale),
                "polygon aperture diameter",
            )?;
            let rotation = polygon.rotation.unwrap_or(0.0);
            let mut curve = curve::rotated_with_context(
                &curve::regular_ngon_with_context(
                    polygon.vertices as usize,
                    required_real(diameter * 0.5, "polygon aperture radius")?,
                    GeometryContext::new(decisions.predicate_policy()),
                )
                .map(|outcome| decisions.consume_geometry(outcome))
                .map_err(|error| IoError::Construction {
                    format: "Gerber",
                    source: error,
                })?,
                required_real(rotation, "polygon rotation")?,
                GeometryContext::new(decisions.predicate_policy()),
            )
            .map(|outcome| decisions.consume_geometry(outcome))
            .map_err(|error| IoError::Construction {
                format: "Gerber",
                source: error,
            })?;
            if let Some(hole_diameter) = polygon.hole_diameter {
                let hole_diameter = positive(
                    aperture_transform.scale_length(hole_diameter * unit_scale),
                    "polygon aperture hole diameter",
                )?;
                if hole_diameter >= diameter {
                    return Err(IoError::MalformedInput(
                        "Gerber aperture hole must be smaller than its outer diameter".into(),
                    ));
                }
                curve = add_aperture_hole(
                    curve,
                    curve::circle_with_context(
                        required_real(hole_diameter * 0.5, "polygon aperture hole radius")?,
                        64,
                        GeometryContext::new(decisions.predicate_policy()),
                    )
                    .map(|outcome| decisions.consume_geometry(outcome))
                    .map_err(|error| IoError::Construction {
                        format: "Gerber",
                        source: error,
                    })?,
                    decisions,
                )?;
            }
            curve
        },
        Aperture::Macro(..) => {
            return Err(IoError::Unsupported {
                format: "Gerber",
                detail: "aperture macro flashes are not supported".into(),
            });
        },
    };

    curve = apply_aperture_transform(curve, aperture_transform, decisions)?;
    curve::translated_with_context(
        &curve,
        required_real(center.x, "flash center x")?,
        required_real(center.y, "flash center y")?,
        GeometryContext::new(decisions.predicate_policy()),
    )
    .map(|outcome| decisions.consume_geometry(outcome))
    .map_err(|error| IoError::Construction {
        format: "Gerber",
        source: error,
    })
}

/// Subtracts a centered aperture hole with native regularized Boolean decisions.
/// Consumes operation certainty and maps failures to Gerber geometry diagnostics;
/// this operation alone does not certify containment of the hole in the aperture.
fn add_aperture_hole(
    outer: CurveRegion2,
    hole: CurveRegion2,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    decisions
        .exact_curve(|| outer.boolean_region(&hole, hypercurve::BooleanOp::Difference))
        .map_err(|error| IoError::Geometry {
            format: "Gerber",
            detail: format!("aperture-hole subtraction failed: {error}"),
        })
}

impl ApertureTransform {
    /// Multiplies a dimension by the modal binary64 scale; callers validate positivity.
    fn scale_length(self, value: f64) -> f64 {
        value * self.scaling.scale
    }
}

/// Builds a centered rectangle or sampled obround with an optional circular hole.
/// Requires positive scaled dimensions; an obround uses half the smaller dimension
/// as radius and sixteen chords per quarter. A hole must be positive and smaller
/// than both dimensions. Mirror/rotation are applied by the caller afterward.
fn aperture_rect_curve(
    rect: &Rectangular,
    unit_scale: f64,
    aperture_transform: ApertureTransform,
    rounded: bool,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    let width = positive(
        aperture_transform.scale_length(rect.x * unit_scale),
        "rectangular aperture width",
    )?;
    let height = positive(
        aperture_transform.scale_length(rect.y * unit_scale),
        "rectangular aperture height",
    )?;
    let mut curve = curve::translated_with_context(
        &if rounded {
            curve::rounded_rectangle_with_context(
                required_real(width, "rectangular aperture width")?,
                required_real(height, "rectangular aperture height")?,
                required_real(width.min(height) * 0.5, "obround aperture radius")?,
                16,
                GeometryContext::new(decisions.predicate_policy()),
            )
            .map(|outcome| decisions.consume_geometry(outcome))
            .map_err(|error| IoError::Construction {
                format: "Gerber",
                source: error,
            })?
        } else {
            curve::rectangle_with_context(
                required_real(width, "rectangular aperture width")?,
                required_real(height, "rectangular aperture height")?,
                GeometryContext::new(decisions.predicate_policy()),
            )
            .map(|outcome| decisions.consume_geometry(outcome))
            .map_err(|error| IoError::Construction {
                format: "Gerber",
                source: error,
            })?
        },
        required_real(-width * 0.5, "rectangular aperture x origin")?,
        required_real(-height * 0.5, "rectangular aperture y origin")?,
        GeometryContext::new(decisions.predicate_policy()),
    )
    .map(|outcome| decisions.consume_geometry(outcome))
    .map_err(|error| IoError::Construction {
        format: "Gerber",
        source: error,
    })?;

    if let Some(hole_diameter) = rect.hole_diameter {
        let hole_diameter = positive(
            aperture_transform.scale_length(hole_diameter * unit_scale),
            "rectangular aperture hole diameter",
        )?;
        if hole_diameter >= width.min(height) {
            return Err(IoError::MalformedInput(
                "Gerber aperture hole must fit inside its outer aperture".into(),
            ));
        }
        curve = add_aperture_hole(
            curve,
            curve::circle_with_context(
                required_real(hole_diameter * 0.5, "rectangular aperture hole radius")?,
                64,
                GeometryContext::new(decisions.predicate_policy()),
            )
            .map(|outcome| decisions.consume_geometry(outcome))
            .map_err(|error| IoError::Construction {
                format: "Gerber",
                source: error,
            })?,
            decisions,
        )?;
    }

    Ok(curve)
}

/// Builds a straight standard-aperture exposure from the hull of endpoint outlines.
/// Equal endpoints use flash construction, including holes. Nonzero-length strokes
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
    if nearly_same(start, end) {
        return flash_to_curve(aperture, start, unit_scale, aperture_transform, decisions);
    }

    match aperture {
        Aperture::Circle(circle) => {
            let radius = aperture_transform.scale_length(circle.diameter * unit_scale) * 0.5;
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
            let radius = aperture_transform.scale_length(circle.diameter * unit_scale) * 0.5;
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
                aperture_transform.scale_length(circle.diameter * unit_scale) * 0.5,
                "circle stroke radius",
            )?;
            circle_points(radius, 64)
        },
        Aperture::Rectangle(rect) => {
            let hw = positive(
                aperture_transform.scale_length(rect.x * unit_scale) * 0.5,
                "rectangular stroke half-width",
            )?;
            let hh = positive(
                aperture_transform.scale_length(rect.y * unit_scale) * 0.5,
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
                aperture_transform.scale_length(rect.x * unit_scale),
                "obround stroke width",
            )?;
            let height = positive(
                aperture_transform.scale_length(rect.y * unit_scale),
                "obround stroke height",
            )?;
            rounded_rect_points(width, height, width.min(height) * 0.5, 16)
        },
        Aperture::Polygon(polygon) => {
            if polygon.vertices < 3 {
                return Err(IoError::MalformedInput(
                    "Gerber polygon aperture requires at least three vertices".into(),
                ));
            }
            let radius = positive(
                aperture_transform.scale_length(polygon.diameter * unit_scale) * 0.5,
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

/// Resolves the center, start radius and directed sweep of a signed-center command.
/// Requires positive finite start radius and finite end radius within a scaled
/// binary64 allowance. Exact coordinate equality selects a full turn; direction
/// combines the command mode and image orientation. The radial allowance
/// does not certify that the original decimal points share a circle.
fn circular_interpolation(
    start: Coord<f64>,
    end: Coord<f64>,
    offset: Coord<f64>,
    mode: InterpolationMode,
    orientation_reversed: bool,
) -> Result<CircularInterpolation, IoError> {
    let center = Coord {
        x: start.x + offset.x,
        y: start.y + offset.y,
    };
    let radius = (start.x - center.x).hypot(start.y - center.y);
    if !radius.is_finite() || radius <= 0.0 {
        return Err(IoError::MalformedInput(
            "Gerber circular interpolation requires a finite non-zero center offset".into(),
        ));
    }
    let end_radius = (end.x - center.x).hypot(end.y - center.y);
    let full_circle = nearly_same(start, end);
    let radius_scale = radius.max(end_radius).max(1.0);
    // Finite-coordinate admission allowance, scaled to the observed radii.
    // This heuristic does not prove that the original decimal endpoints share
    // a circle, nor is it retained as a source-fidelity or topology certificate.
    let radius_roundoff_bound = 32.0 * f64::EPSILON * radius_scale;
    if !end_radius.is_finite()
        || (!full_circle && (end_radius - radius).abs() > radius_roundoff_bound)
    {
        return Err(IoError::MalformedInput(
            "Gerber circular interpolation endpoints do not share one center radius".into(),
        ));
    }

    let start_angle = (start.y - center.y).atan2(start.x - center.x);
    let mut end_angle = (end.y - center.y).atan2(end.x - center.x);
    let clockwise = (mode == InterpolationMode::ClockwiseCircular) ^ orientation_reversed;

    if full_circle {
        end_angle = if clockwise {
            start_angle - std::f64::consts::TAU
        } else {
            start_angle + std::f64::consts::TAU
        };
    }

    let mut sweep = end_angle - start_angle;
    if clockwise && sweep >= 0.0 {
        sweep -= std::f64::consts::TAU;
    } else if !clockwise && sweep <= 0.0 {
        sweep += std::f64::consts::TAU;
    }
    Ok(CircularInterpolation {
        center,
        radius,
        start_angle,
        sweep,
        full_circle,
    })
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
    let mut sweep = end_angle - start_angle;
    if clockwise && sweep >= 0.0 {
        sweep -= std::f64::consts::TAU;
    } else if !clockwise && sweep <= 0.0 {
        sweep += std::f64::consts::TAU;
    }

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

/// Closes at least three coordinate entries and admits their finite material contour.
/// Native contour/region construction owns validation and topology; entry count
/// alone does not prove distinct vertices. Certainty is consumed for the promoted
/// polygon, while geometry failures are converted to format-specific diagnostics.
fn polygon_from_coords(
    mut points: Vec<Coord<f64>>,
    decisions: &GeometryDecisions,
) -> Result<CurveRegion2, IoError> {
    if points.len() < 3 {
        return Err(IoError::Geometry {
            format: "Gerber",
            detail: "contour has fewer than three points".into(),
        });
    }
    if points.first() != points.last() {
        points.push(points[0]);
    }
    let points = points
        .into_iter()
        .map(|coord| [coord.x, coord.y])
        .collect::<Vec<_>>();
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

/// Materializes repeat instances in X-major/Y-minor order, consuming translation receipts.
/// Without repeat state, returns the original region. Count multiplication is
/// checked, but allocations/work have no total bound. Translation products are
/// binary64 before exact promotion; zero spacing can retain duplicate instances.
fn repeat_curves(
    curve: CurveRegion2,
    step_repeat: Option<StepRepeatState>,
    decisions: &GeometryDecisions,
) -> Result<Vec<CurveRegion2>, IoError> {
    let Some(step_repeat) = step_repeat else {
        return Ok(vec![curve]);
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
    let mut curves = Vec::with_capacity(count);
    for x in 0..step_repeat.repeat_x {
        for y in 0..step_repeat.repeat_y {
            curves.push(
                curve::translated_with_context(
                    &curve,
                    real(f64::from(x) * step_repeat.distance_x).ok_or(
                        IoError::UnrepresentableCoordinate {
                            format: "Gerber",
                            field: "step-repeat x translation",
                            target: "Real",
                        },
                    )?,
                    real(f64::from(y) * step_repeat.distance_y).ok_or(
                        IoError::UnrepresentableCoordinate {
                            format: "Gerber",
                            field: "step-repeat y translation",
                            target: "Real",
                        },
                    )?,
                    GeometryContext::new(decisions.predicate_policy()),
                )
                .map(|outcome| decisions.consume_geometry(outcome))
                .map_err(|error| IoError::Construction {
                    format: "Gerber",
                    source: error,
                })?,
            );
        }
    }
    Ok(curves)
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

/// Maps the format's four discrete image rotations to counterclockwise degrees.
const fn image_rotation_degrees(rotation: ImageRotation) -> f64 {
    match rotation {
        ImageRotation::None => 0.0,
        ImageRotation::CCW_90 => 90.0,
        ImageRotation::CCW_180 => 180.0,
        ImageRotation::CCW_270 => 270.0,
    }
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
    points.dedup_by(|a, b| nearly_same(*a, *b));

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

/// Requires a strictly positive native orientation under the crate's strict policy.
/// Finite binary coordinates are promoted exactly; zero/negative returns false,
/// conversion failure or an undecided sign returns an error rather than a guessed turn.
fn is_left_turn(origin: Coord<f64>, a: Coord<f64>, b: Coord<f64>) -> Result<bool, IoError> {
    let origin = real(origin.x)
        .zip(real(origin.y))
        .map(|(x, y)| hyperlimit::Point2::new(x, y))
        .ok_or(IoError::UnrepresentableCoordinate {
            format: "Gerber",
            field: "hull origin",
            target: "Real",
        })?;
    let a = real(a.x)
        .zip(real(a.y))
        .map(|(x, y)| hyperlimit::Point2::new(x, y))
        .ok_or(IoError::UnrepresentableCoordinate {
            format: "Gerber",
            field: "hull point",
            target: "Real",
        })?;
    let b = real(b.x)
        .zip(real(b.y))
        .map(|(x, y)| hyperlimit::Point2::new(x, y))
        .ok_or(IoError::UnrepresentableCoordinate {
            format: "Gerber",
            field: "hull point",
            target: "Real",
        })?;
    match hyperlimit::orient2(&origin, &a, &b, crate::PREDICATE_POLICY).value() {
        Some(hyperlimit::Sign::Positive) => Ok(true),
        Some(hyperlimit::Sign::Zero | hyperlimit::Sign::Negative) => Ok(false),
        None => Err(IoError::Geometry {
            format: "Gerber",
            detail: "convex-hull orientation is indeterminate".into(),
        }),
    }
}

/// Tests componentwise binary64 equality despite the historical name; uses no tolerance.
/// Signed zeros compare equal and NaNs do not compare equal.
fn nearly_same(a: Coord<f64>, b: Coord<f64>) -> bool {
    a.x == b.x && a.y == b.y
}

/// Returns the binary64 millimeter conversion factor (one or the literal `25.4`).
/// The inch factor is not represented here as the exact rational 127/5.
const fn unit_scale(unit: Unit) -> f64 {
    match unit {
        Unit::Millimeters => 1.0,
        Unit::Inches => 25.4,
    }
}
