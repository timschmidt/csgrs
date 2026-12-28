//! Straight-track bodies from exact KiCad millimetre tokens.

use std::cmp::Ordering;
use std::collections::HashMap;
use std::fmt;

use hyperlimit::{PredicatePolicy, compare_reals};
use hypersolve::work_budget::{self, BudgetExceeded};

use super::{CopperFeature, CopperKind, midpoint_scalar, net_name};
use crate::geometry::{SourceScalar, SourceUnit, polygons_to_profile, stroke_polygon};
use crate::sexp::Sexp;
use crate::{LayerMetadata, PcbGeometryUncertainty, PcbRegion, Scalar};

/// A straight track prevented the loader from publishing a complete board.
///
/// [`super::load_kicad_pcb`] retains this type inside its `anyhow::Error`, so
/// callers can use `downcast_ref::<TrackLoadError>()` through path context.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TrackLoadError {
    /// Zero-based index among the board's `segment` records.
    pub segment_index: usize,
    /// Source, representation, predicate, or resource failure.
    pub failure: TrackLoadFailure,
}

/// Why a straight track could not be loaded.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TrackLoadFailure {
    /// A required source field is absent.
    MissingField {
        /// KiCad field name.
        field: &'static str,
    },
    /// A required source field occurs more than once.
    DuplicateField {
        /// KiCad field name.
        field: &'static str,
    },
    /// A source field has the wrong number of values.
    InvalidArity {
        /// KiCad field name.
        field: &'static str,
        /// Required number of values, excluding the field name.
        expected: usize,
        /// Observed number of values, excluding the field name.
        actual: usize,
    },
    /// A source value is not a supported exact numeric atom.
    InvalidNumber {
        /// KiCad field name.
        field: &'static str,
        /// Zero-based position among the field's values.
        value_index: usize,
    },
    /// The exact source width is negative.
    NegativeWidth,
    /// The exact width's sign could not be established under STRICT.
    UndecidedWidth,
    /// A shared work budget denied an operation.
    BudgetExceeded(
        /// Denial reported by the active shared budget.
        BudgetExceeded,
    ),
    /// A positive width passed validation but the native material was empty.
    EmptyMaterial,
    /// Native construction did not produce usable geometry.
    Geometry(
        /// Failed native construction or emptiness check.
        PcbGeometryUncertainty,
    ),
}

impl fmt::Display for TrackLoadError {
    /// Display one-based segment and field positions for board authors.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "KiCad segment {}: ", self.segment_index + 1)?;
        match &self.failure {
            TrackLoadFailure::MissingField { field } => write!(f, "missing {field}"),
            TrackLoadFailure::DuplicateField { field } => write!(f, "duplicate {field}"),
            TrackLoadFailure::InvalidArity {
                field,
                expected,
                actual,
            } => {
                write!(f, "{field} requires {expected} values, found {actual}")
            }
            TrackLoadFailure::InvalidNumber { field, value_index } => {
                write!(f, "invalid numeric value {} in {field}", value_index + 1)
            }
            TrackLoadFailure::NegativeWidth => write!(f, "width must not be negative"),
            TrackLoadFailure::UndecidedWidth => write!(f, "width sign is undecided under STRICT"),
            TrackLoadFailure::BudgetExceeded(error) => write!(f, "{error}"),
            TrackLoadFailure::EmptyMaterial => {
                write!(f, "positive-width track produced empty geometry")
            }
            TrackLoadFailure::Geometry(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for TrackLoadError {
    /// Expose underlying budget and native errors for callers inspecting the chain.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match &self.failure {
            TrackLoadFailure::BudgetExceeded(error) => Some(error),
            TrackLoadFailure::Geometry(error) => Some(error),
            _ => None,
        }
    }
}

/// Give a shared work denial precedence over a native geometry result.
fn check_budget() -> Result<(), TrackLoadFailure> {
    match work_budget::exhaustion() {
        Some(error) => Err(TrackLoadFailure::BudgetExceeded(error)),
        None => Ok(()),
    }
}

/// Require exactly one named list with the expected number of values.
/// Report duplicates before arity errors.
fn field<'a>(
    segment: &'a Sexp,
    name: &'static str,
    expected: usize,
) -> Result<&'a Sexp, TrackLoadFailure> {
    let mut fields = segment.named_children(name);
    let value = fields
        .next()
        .ok_or(TrackLoadFailure::MissingField { field: name })?;
    if fields.next().is_some() {
        return Err(TrackLoadFailure::DuplicateField { field: name });
    }
    let actual = value.children().len() - 1;
    if actual != expected {
        return Err(TrackLoadFailure::InvalidArity {
            field: name,
            expected,
            actual,
        });
    }
    Ok(value)
}

/// Parse an exact millimetre value by zero-based position after the field name.
/// A nested list or invalid atom reports that same position.
fn number(
    field: &Sexp,
    name: &'static str,
    index: usize,
) -> Result<SourceScalar, TrackLoadFailure> {
    field
        .atom_at(index + 1)
        .and_then(|token| SourceScalar::parse(SourceUnit::KiCadMillimeter, token))
        .ok_or(TrackLoadFailure::InvalidNumber {
            field: name,
            value_index: index,
        })
}

/// Validate both points and the width before omitting a zero-width track.
/// Use a native disk for exact coincidence and an exact butt rectangle
/// otherwise. Require nonempty material and preserve the exact midpoint.
/// The source grid is advisory. Native construction consumes the parsed
/// values directly, even when no finite drawing can show all four corners.
/// A missing layer becomes `unknown` and an absent net stays unassigned.
fn parse_segment(
    segment: &Sexp,
    nets: &HashMap<i32, String>,
) -> Result<Option<CopperFeature>, TrackLoadFailure> {
    check_budget()?;
    let start = field(segment, "start", 2)?;
    let start = [number(start, "start", 0)?, number(start, "start", 1)?];
    let end = field(segment, "end", 2)?;
    let end = [number(end, "end", 0)?, number(end, "end", 1)?];
    let width = number(field(segment, "width", 1)?, "width", 0)?;
    let sign = compare_reals(&width.value, &Scalar::zero(), PredicatePolicy::STRICT).value();
    check_budget()?;
    match sign {
        Some(Ordering::Less) => return Err(TrackLoadFailure::NegativeWidth),
        // All required exact fields have been checked. No finite projection is
        // needed to establish the regularized empty set of a zero-width track.
        Some(Ordering::Equal) => return Ok(None),
        Some(Ordering::Greater) => {}
        None => return Err(TrackLoadFailure::UndecidedWidth),
    }
    let metadata = Some(LayerMetadata {
        name: "KiCad segment".to_string(),
    });
    // SourceScalar parses rationals. Equality here certifies source coincidence;
    // endpoints that merely round to the same binary64 pair are not a disk.
    let region = if start[0].value == end[0].value && start[1].value == end[1].value {
        let center = [start[0].value.clone(), start[1].value.clone()];
        let native = crate::geometry::circle_region(&center, &crate::scalar::half(&width.value));
        check_budget()?;
        PcbRegion::new(native.map_err(TrackLoadFailure::Geometry)?, metadata)
    } else {
        let polygon = stroke_polygon(
            &start.each_ref().map(|v| v.value.clone()),
            &end.each_ref().map(|v| v.value.clone()),
            &width.value,
        );
        check_budget()?;
        polygons_to_profile(vec![polygon], metadata)
    };
    let empty = region.try_is_empty();
    check_budget()?;
    if empty.map_err(TrackLoadFailure::Geometry)? {
        return Err(TrackLoadFailure::EmptyMaterial);
    }
    let location = midpoint_scalar(
        &start.map(|value| value.value),
        &end.map(|value| value.value),
    );
    check_budget()?;
    Ok(Some(CopperFeature {
        layer: segment
            .named_child("layer")
            .and_then(|layer| layer.atom_at(1))
            .unwrap_or("unknown")
            .to_string(),
        net: net_name(segment, nets),
        kind: CopperKind::Segment,
        region,
        location,
    }))
}

/// Append tracks in file order. The first failure carries its index among
/// all segments, including zero-width ones. The loader discards prior
/// output on failure.
pub(super) fn parse_segments(
    root: &Sexp,
    nets: &HashMap<i32, String>,
    copper: &mut Vec<CopperFeature>,
) -> Result<(), TrackLoadError> {
    for (segment_index, segment) in root.named_children("segment").enumerate() {
        if let Some(feature) = parse_segment(segment, nets).map_err(|failure| TrackLoadError {
            segment_index,
            failure,
        })? {
            copper.push(feature);
        }
    }
    Ok(())
}
