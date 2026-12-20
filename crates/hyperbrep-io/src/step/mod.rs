//! Typed STEP decoding and exact, unit-aware geometry exchange.
//!
//! Syntax, header structure, entity interpretation and native model validation
//! are separate boundaries. Unmapped source records remain in [`StepFile`].
//! Importing an explicitly selected representation does not claim that every
//! product or assembly in the file has been converted.

mod advanced;
mod decode;
mod error;
mod faceted;
mod geometry;
/// Standard header fields, cardinalities and declared DATA schemas.
mod header;
mod imported;
mod representation;
/// STEP string directives, decoded byte limits and original source positions.
mod text;
mod units;
mod write;

/// Associates a decoding or import failure with its source entity when available.
///
pub use error::Error;
/// Separates unsupported mappings and admission limits from native validation failures.
///
pub use error::ErrorKind;
/// Identifies the import allowance consumed by a decoding or construction step.
///
pub use error::Resource;
/// Retains decoded file metadata and declared schemas alongside the original syntax.
///
pub use header::Header;
/// Distinguishes directed polygon segments from explicit uses after bound orientation.
///
pub use imported::EdgeUseSource;
/// Owns a checked model in metres and the source identities behind its solid.
///
pub use imported::ImportedBody;
/// Groups validated bodies, unit conversions and the record of interpreted entities.
///
pub use imported::ImportedRepresentation;
/// Maps the directed fraction along an edge to a possibly decreasing source parameter.
///
pub use imported::SourceCurveParameters;
/// Links a native edge to its STEP geometry, master curve and parameter maps.
///
pub use imported::SourceEdge;
/// Tracks one directed occurrence through a face bound and its loop.
///
pub use imported::SourceEdgeUse;
/// Binds an imported face to its STEP identity and support chart.
///
pub use imported::SourceFace;
/// Converts native UV coordinates to source parameters without reducing periodic lifts.
///
pub use imported::SourceSurfaceParameters;
/// Associates a native vertex with its authored point or explicit vertex identity.
///
pub use imported::SourceVertex;
/// Distinguishes shareable faceted point aliases from explicit topological vertices.
///
pub use imported::VertexSource;
/// Records the length scale, optional angular units and unapplied uncertainty metadata.
///
pub use units::ContextUnits;
/// Carries a declared magnitude in SI units without authorizing geometric welding.
///
pub use units::Uncertainty;
/// Preserves the source unit identity and exact scale to SI.
///
pub use units::Unit;
/// Separates length, plane angle and solid angle for unit conversion.
///
pub use units::UnitKind;
/// Pairs the advanced exchange text with mappings back to selected native geometry.
///
pub use write::AdvancedStep;
/// Pairs faceted exchange text with the correspondence between native and output topology.
///
pub use write::FacetedStep;
/// Selects one occurrence of a native solid for export in either encoding.
///
pub use write::StepBody;
/// Chooses the output length scale, authored metadata and writer allowances.
///
pub use write::StepWriteOptions;
/// Identifies the failing selection and native entity when export has reached them.
///
pub use write::WriteError;
/// Explains why the requested exact encoding could not be published.
///
pub use write::WriteErrorKind;
/// Converts metre coordinates using an exact positive scale expressible in decimal.
///
pub use write::WriteLengthUnit;
/// Bounds output size, entity and edge-use counts and selected numeric expansions.
///
pub use write::WriteLimits;
/// Identifies the exceeded output allowance, including encoded string length.
///
pub use write::WriteResource;
/// Relates a selected solid to the emitted shell and all its topology reports.
///
pub use write::WrittenAdvancedBody;
/// Tracks the spatial curve and parameter interval shared by directed uses.
///
pub use write::WrittenAdvancedEdge;
/// Links one directed native use to the oriented edge emitted for that occurrence.
///
pub use write::WrittenAdvancedEdgeUse;
/// Records the output surface, transformed chart and emitted orientation.
///
pub use write::WrittenAdvancedFace;
/// Connects the native vertex to both its STEP vertex and point identifiers.
///
pub use write::WrittenAdvancedVertex;
/// Associates a native wire with its output bound and directed edge loop.
///
pub use write::WrittenAdvancedWire;
/// Accounts for a faceted solid from its shell down to the closing polygon segments.
///
pub use write::WrittenBody;
/// Locates a directed native use by output polygon and zero-based segment index.
///
pub use write::WrittenEdgeUse;
/// Tracks the new plane and face entities chosen for a faceted boundary.
///
pub use write::WrittenFace;
/// Maps native UV coordinates into the emitted chart with its output units.
///
pub use write::WrittenSurfaceParameters;
/// Identifies the emitted coordinate point reused for a native faceted vertex.
///
pub use write::WrittenVertex;
/// Records the polygon and face bound for an outer boundary or hole.
///
pub use write::WrittenWire;
/// Encode selected solids with explicit spatial curves and supported exact surfaces.
///
pub use write::write_advanced;
/// Encode planar solids with straight edges as polygons in new plane charts.
///
pub use write::write_faceted;

use crate::part21::{self, Exchange, NumberLimits, ReadLimits};
use hyperbrep::{BudgetOutcome, OperationContext};

/// Explicit input and decoded HEADER allowances.
#[derive(Clone, Copy, Debug)]
pub struct StepReadOptions {
    /// Part 21 syntax admission.
    pub syntax: ReadLimits,
    /// Total decoded HEADER and DATA-section argument text bytes.
    pub header_text_bytes: usize,
}
impl Default for StepReadOptions {
    /// Use default syntax limits and allow four MiB of decoded header and section text.
    fn default() -> Self {
        Self {
            syntax: ReadLimits::default(),
            header_text_bytes: 4 * 1024 * 1024,
        }
    }
}

/// Cumulative typed-mapping allowances, renewed for each public import.
///
/// These cardinalities and the separate solver context do not bound all native
/// validation work, scalar coefficient growth, elapsed time or heap bytes.
#[derive(Clone, Copy, Debug)]
pub struct ImportLimits {
    /// Exact decimal materialization limits per numeric lexeme.
    pub number: NumberLimits,
    /// Entity lookup attempts, including repeated uses.
    pub entity_visits: usize,
    /// Numeric materialization attempts, including invalid attribute types.
    pub scalars: usize,
    /// Total UTF-8 bytes emitted by name/metadata decoding.
    pub text_bytes: usize,
    /// Directed polygon segments or explicit edge uses admitted to native topology.
    pub edge_uses: usize,
    /// Cumulative entries in expanded spline knot vectors, charged before allocation.
    pub spline_knots: usize,
    /// Maximum numerator/denominator bit bound for resolved unit scales.
    /// Products are admitted using sums of operand bit lengths before multiplication.
    /// This conservative bound can reject a product whose factors would cancel.
    pub unit_scale_bits: usize,
}
impl Default for ImportLimits {
    /// Allow one million visits, scalar attempts and expanded knots each, 250,000 edge uses,
    /// four MiB of text and 65,536 bits per resolved scale component.
    fn default() -> Self {
        Self {
            number: NumberLimits::default(),
            entity_visits: 1_000_000,
            scalars: 1_000_000,
            text_bytes: 4 * 1024 * 1024,
            edge_uses: 250_000,
            spline_knots: 1_000_000,
            unit_scale_bits: 65_536,
        }
    }
}

/// Original exchange plus a structurally checked, decoded standard header.
#[derive(Debug)]
pub struct StepFile<'a> {
    /// Complete exchange borrowing the input, including unselected and unknown records.
    syntax: Exchange<'a>,
    /// Decoded standard header checked when this file was read.
    header: Header,
}
impl<'a> StepFile<'a> {
    /// Reads bounded syntax and standard header attributes without building geometry.
    ///
    /// Extra HEADER records and all DATA entities remain in the syntax document.
    /// Header checks cover order, cardinalities, types, implementation level and
    /// section/schema declarations. Complete EXPRESS/AP conformance remains unchecked.
    /// Header errors have no entity ID. Unexpected or repeated records point to
    /// their keyword, missing trailing records to the header's `ENDSEC`, and
    /// missing attributes to the owning record. Missing DATA parameters point
    /// to the opening parenthesis or the bare `DATA` keyword.
    pub fn read(input: &'a [u8], options: &StepReadOptions) -> Result<Self, Error> {
        let syntax = part21::parse(input, &options.syntax)
            .map_err(|e| Error::at(None, e.offset, ErrorKind::Syntax(e)))?;
        let header = header::read(&syntax, options.header_text_bytes)?;
        Ok(Self { syntax, header })
    }
    /// All original records, including unsupported or unselected entities.
    pub fn syntax(&self) -> &Exchange<'a> {
        &self.syntax
    }
    /// Decoded standard header.
    pub fn header(&self) -> &Header {
        &self.header
    }

    /// Imports every supported item of one selected shape representation into validated native bodies.
    ///
    /// Model coordinates are metres. Conversion factors are authored exact
    /// rationals; names such as "inch" never override a declared factor.
    /// Unsupported items, missing geometry and inconsistent face/loop senses
    /// fail the whole selected import. No healing, fitting or tolerance merging
    /// occurs. Other file entities remain addressable in [`Self::syntax`].
    /// Missing dependencies identify the referring record and exact token in that record.
    /// An absent directly selected representation has no referring record.
    /// A schema refusal precedes lookup and reports the requested ID alongside
    /// the first unsupported string in `FILE_SCHEMA`, even for unused schemas.
    pub fn import_representation(
        &self,
        representation: u64,
        limits: &ImportLimits,
        context: &OperationContext,
    ) -> BudgetOutcome<Result<ImportedRepresentation, Error>> {
        context.evaluate(|| representation::import(self, representation, limits))
    }

    /// Resolves a 3D context's units and uncertainty metadata without geometry.
    /// A missing directly selected context has no source location. Missing dependencies
    /// carry the referring entity and the original reference-token offset.
    pub fn context_units(&self, entity: u64, limits: &ImportLimits) -> Result<ContextUnits, Error> {
        decode::Resolver::new(self, limits).context_units(entity.into())
    }
}
