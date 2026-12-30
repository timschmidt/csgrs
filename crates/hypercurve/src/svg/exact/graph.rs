//! Retained source and parameter definitions, in dependency order.
//!
//! References share replayed objects; neither an address nor a stored success
//! flag establishes mathematical identity. Every definition is checked before
//! any path is published. Single paths with bare authored controls can use version 3.
//! Version 5 shares the same definitions across multiple boundary paths.

use super::{
    ExactReader, ExactWriter, checked_storage, encode_bytes, extension_overflow, malformed, storage,
};
use crate::{
    BezierAlgebraicParameter2, BezierParallel2, BezierParallelSource2, BezierParameter2,
    BezierParameterInterval, BezierParameterPolynomial, BezierParameterRange2, Classification,
    Curve2, CurveContext, CurveGeometry2, CurveOperation2, CurveParameterRange2, CurvePath2,
    CurveResult, ExactCurveError, Real, SvgError, SvgResult,
};
use std::collections::HashMap;

/// Replays native circle proofs and checks refuted support claims.
#[cfg(test)]
mod circle_certificate_tests;
/// Encodes circle frames, their selected contacts and finite circular ranges.
mod circles;
/// Reconstructs the source path, verification and edits behind a fidelity claim.
pub(super) mod fidelity;
/// Checks replay of parallel normal frames, contacts, cusps and depth limits.
#[cfg(test)]
mod parallel_circle_tests;
/// Writes and checks shared point dependencies, chords and selected parameter expressions.
pub(super) mod points;
/// Rebuilds a selected real branch over its polynomial topology.
mod polynomial;
/// Exercises selected chart endpoints, traversal, pole exclusion and region reconstruction.
#[cfg(test)]
mod retained_bezier_tests;
/// Rechecks the saved endpoint images of a finite homogeneous source range.
mod selected_rational;

/// Text discriminator for a single path with shared graph definitions.
pub(super) const PREFIX: &str = "4:";
/// Binary header for one path, independent of its text discriminator.
pub(super) const MAGIC: &[u8; 4] = b"HCP4";
/// Text discriminator for multiple paths sharing one definition table.
pub(super) const PATHS_PREFIX: &str = "5:";
/// Binary header for the compound boundary format.
const PATHS_MAGIC: &[u8; 4] = b"HCP5";
/// One curve in the authored control or primitive encoding.
pub(super) const NATIVE_CURVE: u8 = 0;
/// An exact scalar parameter serialized by value.
const SCALAR_PARAMETER: u8 = 1;
/// Power coefficients and an interval selecting one polynomial root.
const SELECTED_ROOT: u8 = 2;
/// A linear-fractional image referring back to its selected base parameter.
const PARAMETER_IMAGE: u8 = 3;
/// A native support and its oriented range in the original chart.
const SOURCE_RESTRICTION: u8 = 4;
/// A signed normal distance on an earlier native Bézier source.
const PARALLEL_SUPPORT: u8 = 5;
/// A finite oriented parameter range on an earlier parallel support.
const PARALLEL_RANGE: u8 = 6;
/// An affine-control rational quadratic with a circle to revalidate.
pub(super) const CIRCULAR_CONIC: u8 = 31;
/// An oriented subarc with both parameter bounds in the source unit interval.
const RETAINED_BEZIER: u8 = 32;
/// A native homogeneous Bézier chart followed by its claimed center and positive squared radius.
pub(super) const HOMOGENEOUS_CIRCLE: u8 = 43;
/// A finite range in the original Bézier chart, which can extend beyond the unit interval.
const FINITE_BEZIER_RANGE: u8 = 44;

/// Writes one graph followed by the path’s ordered curve references within the byte limit.
pub(super) fn encode_path(
    path: &CurvePath2,
    max_bytes: usize,
    max_point_depth: usize,
) -> SvgResult<String> {
    if path.curves().len() > max_bytes / 4 {
        return Err(extension_overflow());
    }
    let mut graph = GraphWriter::new(max_bytes, max_point_depth);
    graph.writer.write_bytes(MAGIC)?;
    graph.writer.write_len(0)?;
    let references = graph.curve_references(path)?;
    graph.writer.bytes[4..8].copy_from_slice(&graph.count.to_be_bytes());
    graph.writer.write_len(references.len())?;
    for reference in references {
        graph.writer.write_u32(reference)?;
    }
    encode_bytes(PREFIX, &graph.writer.bytes)
}

/// Emits definitions before their dependents and memoizes immutable owners for this document.
struct GraphWriter {
    /// Binary payload and scalar codec subject to the extension byte limit.
    writer: ExactWriter,
    /// Next definition index, also the final table length.
    count: u32,
    // These pointers memoize live immutable storage, never leave the encoder,
    // and do not merge independently authored definitions by geometric fit.
    /// Indices for native geometry held by the input path or construction.
    sources: HashMap<*const CurveGeometry2, u32>,
    /// Selected roots and their indices, keyed by live polynomial storage.
    parameters: HashMap<*const BezierParameterPolynomial, (BezierAlgebraicParameter2, u32)>,
    /// Source record shared by distances derived from the same immutable support.
    parallel_sources: HashMap<*const BezierParallelSource2, (BezierParallel2, u32)>,
    /// Retained parallel owners and indices keyed by their distance storage.
    parallels: HashMap<*const Real, (BezierParallel2, u32)>,
    /// Homogeneous source owners used by rational points and selected ranges.
    point_sources: HashMap<*const crate::HomogeneousControl2, (crate::RationalBezier2, u32)>,
    /// Point definitions keyed by representation and shared storage.
    points: HashMap<(u8, *const ()), (crate::CurvePoint2, u32)>,
    /// Chord supports keyed by the address of a retained endpoint.
    chords: HashMap<*const crate::CurvePoint2, (crate::BezierAlgebraicChord2, u32)>,
    /// Finite fragment owners whose definitions may be referenced again.
    retained_curves: HashMap<*const crate::BezierSplitFragment2, (Curve2, u32)>,
    /// Shared chord displacement records indexed by construction storage.
    displacements: HashMap<*const (), (crate::CurvePoint2, u32)>,
    /// Dependency depth at each emitted index, including zero for leaves.
    point_depths: Vec<usize>,
    /// Configured ceiling for point dependencies and nested fidelity definitions.
    max_point_depth: usize,
    /// Selected polynomial queries shared by representation and allocation.
    query_parameters:
        HashMap<(bool, *const ()), (crate::selected_query_scalar::SelectedQueryScalar2, u32)>,
    /// A strong reference keeps each topology address valid until the
    /// writer drops. Sharing that reference retains no branch trims,
    /// endpoints or map histories. Addresses never enter the record.
    polynomial_sources: HashMap<
        *const hypersolve::bivariate_topology::BivariateCurveTopology,
        (triomphe::Arc<crate::curve::PolynomialCurveSource2>, u32),
    >,
    /// Selected cusp-semicircle supports shared among their contacts and ranges.
    circles: HashMap<*const (), (crate::bezier_offset::BezierAlgebraicCuspSemicircle2, u32)>,
    /// Parameter definitions scoped to a particular circle record.
    circle_parameters: HashMap<
        (u32, *const ()),
        (
            crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
            u32,
        ),
    >,
    /// Indices of the source path and offset options used by fidelity roots.
    fidelity_constructions: HashMap<*const crate::curve::ParallelFidelityConstruction2, u32>,
    /// Indices of verified candidate roots reused by descendant edits.
    fidelity_roots: HashMap<*const crate::curve::ParallelFidelityReceipt2, u32>,
    /// Indices of shared edit nodes in retained fidelity histories.
    fidelity_steps: HashMap<*const crate::curve::ParallelFidelityStep2, u32>,
    /// Currently active nested fidelity writes, restored when a scope returns.
    active_fidelity_depth: usize,
}

impl GraphWriter {
    /// Starts an empty graph under the caller’s byte and depth limits.
    fn new(max_bytes: usize, max_point_depth: usize) -> Self {
        Self {
            writer: ExactWriter::new(max_bytes),
            count: 0,
            sources: HashMap::new(),
            parameters: HashMap::new(),
            parallel_sources: HashMap::new(),
            parallels: HashMap::new(),
            point_sources: HashMap::new(),
            points: HashMap::new(),
            chords: HashMap::new(),
            retained_curves: HashMap::new(),
            displacements: HashMap::new(),
            point_depths: Vec::new(),
            max_point_depth,
            query_parameters: HashMap::new(),
            circles: HashMap::new(),
            polynomial_sources: HashMap::new(),
            circle_parameters: HashMap::new(),
            fidelity_constructions: HashMap::new(),
            fidelity_roots: HashMap::new(),
            fidelity_steps: HashMap::new(),
            active_fidelity_depth: 0,
        }
    }

    /// Reserve indices for this entire path before encoding its curves
    /// in traversal order. Nested constructions use the same graph.
    fn curve_references(&mut self, path: &CurvePath2) -> SvgResult<Vec<u32>> {
        let mut indices = checked_storage(storage::workspace(path.curves().len()))?;
        for curve in path.curves() {
            indices.push(self.curve(curve)?);
        }
        Ok(indices)
    }

    /// Check the index and depth slot before publishing the new tag.
    fn begin(&mut self, tag: u8) -> SvgResult<u32> {
        let index = self.count;
        let next = index.checked_add(1).ok_or_else(extension_overflow)?;
        checked_storage(storage::reserve_for_append(&mut self.point_depths, 1))?;
        self.writer.write_u8(tag)?;
        self.point_depths.push(0);
        self.count = next;
        Ok(index)
    }

    /// Reuses a previously emitted fragment or emits its complete definition.
    fn curve(&mut self, curve: &Curve2) -> SvgResult<u32> {
        let key = curve.retained_fragment().map(std::ptr::from_ref);
        if let Some((_, index)) = key.and_then(|key| self.retained_curves.get(&key)) {
            return Ok(*index);
        }
        let index = self.curve_definition(curve)?;
        if let Some(key) = key {
            remember(&mut self.retained_curves, key, (curve.clone(), index))?;
        }
        Ok(index)
    }

    /// Dispatches the retained construction and emits dependencies before their references.
    fn curve_definition(&mut self, curve: &Curve2) -> SvgResult<u32> {
        if let Some(branch) = curve.polynomial_branch() {
            return self.polynomial_branch(branch);
        }
        if let Some(crate::BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)) =
            curve.retained_fragment()
        {
            return self.circle_fragment(fragment);
        }
        if let Some(crate::BezierSplitFragment2::AlgebraicChord(chord)) = curve.retained_fragment()
        {
            return self.chord(chord);
        }
        if let Some(crate::BezierSplitFragment2::RetainedBezier {
            reversed,
            start,
            end,
            source_curve,
            ..
        }) = curve.retained_fragment()
        {
            let tag = match in_unit_chart(start, end) {
                Ok(true) => RETAINED_BEZIER,
                Ok(false) => FINITE_BEZIER_RANGE,
                Err(SvgError::Exact(ExactCurveError::Blocked(blocker)))
                    if !blocker.reason().is_resource_failure() =>
                {
                    FINITE_BEZIER_RANGE
                }
                Err(error) => return Err(error),
            };
            let source = self.native_curve(&CurveGeometry2::from_bezier(source_curve.clone()))?;
            let start = self.parameter(start)?;
            let end = self.parameter(end)?;
            let index = self.begin(tag)?;
            self.point_depths[index as usize] =
                self.point_depths[start as usize].max(self.point_depths[end as usize]);
            self.writer.write_u32(source)?;
            self.writer.write_u32(start)?;
            self.writer.write_u32(end)?;
            self.writer.write_bool(*reversed)?;
            return Ok(index);
        }
        if let Some(crate::BezierSplitFragment2::SelectedFiber(fragment)) =
            curve.retained_fragment()
            && let Some(source) = fragment.rational_curve()
        {
            return self.selected_rational_range(fragment, source);
        }
        if let Some(view) = curve.analytic_parallel() {
            let Some((start, end)) = view.range().as_bezier_parameters() else {
                return Err(SvgError::Unsupported(
                    "exact SVG parallels require a retained Bezier parameter definition".into(),
                ));
            };
            let parallel = self.parallel(view.parallel())?;
            let start = self.parameter(start)?;
            let end = self.parameter(end)?;
            let index = self.begin(PARALLEL_RANGE)?;
            self.writer.write_u32(parallel)?;
            self.writer.write_u32(start)?;
            self.writer.write_u32(end)?;
            self.writer.write_bool(view.is_reversed())?;
            return Ok(index);
        }
        if let Some((source, range, reversed)) = curve.source_restriction() {
            let source = self.curve(source)?;
            let start = self.scalar_parameter(range.start())?;
            let end = self.scalar_parameter(range.end())?;
            let index = self.begin(SOURCE_RESTRICTION)?;
            self.point_depths[index as usize] = self.point_depths[start as usize]
                .max(self.point_depths[end as usize])
                .max(self.point_depths[source as usize]);
            self.writer.write_u32(source)?;
            self.writer.write_u32(start)?;
            self.writer.write_u32(end)?;
            self.writer.write_bool(reversed)?;
            return Ok(index);
        }
        if curve.parallel_fidelity_replay().is_some() {
            return self.fidelity_curve(curve);
        }
        let Some(geometry) = curve.geometry() else {
            return Err(SvgError::Unsupported(
                "exact SVG metadata does not encode this generated curve definition".into(),
            ));
        };
        let key = std::ptr::from_ref(geometry);
        if let Some(index) = self.sources.get(&key) {
            return Ok(*index);
        }
        let index = self.native_curve(geometry)?;
        remember(&mut self.sources, key, index)?;
        Ok(index)
    }

    /// Encode native data directly, including temporary source spans whose
    /// address cannot serve as a persistent graph key.
    fn native_curve(&mut self, geometry: &CurveGeometry2) -> SvgResult<u32> {
        // A retained circle is construction evidence, not a cache: later
        // offsets use its exact center and radius instead of reconstructing
        // them from the controls. Replay checks it against the native curve.
        let circle = geometry.retained_bezier_circle();
        let index = self.begin(match (circle, geometry) {
            (Some(_), CurveGeometry2::RationalBezier(_)) => HOMOGENEOUS_CIRCLE,
            (Some(_), _) => CIRCULAR_CONIC,
            (None, _) => NATIVE_CURVE,
        })?;
        self.writer.write_curve(geometry)?;
        if let Some(circle) = circle {
            self.writer.write_point(&circle.center)?;
            self.writer.write_real(&circle.radius_squared)?;
        }
        Ok(index)
    }

    /// Emits the reusable source and signed distance before any finite range on that support.
    fn parallel(&mut self, parallel: &BezierParallel2) -> SvgResult<u32> {
        // Distance belongs to the immutable parallel allocation and identifies
        // that complete support, including its source. Its address stays local.
        let key = std::ptr::from_ref(parallel.distance());
        if let Some((_, index)) = self.parallels.get(&key) {
            return Ok(*index);
        }
        let source = parallel.source();
        let source_key = std::ptr::from_ref(source);
        let source_index = if let Some((_, index)) = self.parallel_sources.get(&source_key) {
            *index
        } else {
            let native = match source {
                BezierParallelSource2::Quadratic(curve) => {
                    CurveGeometry2::QuadraticBezier(curve.clone())
                }
                BezierParallelSource2::Cubic(curve) => CurveGeometry2::CubicBezier(curve.clone()),
                BezierParallelSource2::Rational(curve) => {
                    CurveGeometry2::RationalBezier(curve.clone())
                }
            };
            let index = self.native_curve(&native)?;
            remember(
                &mut self.parallel_sources,
                source_key,
                (parallel.clone(), index),
            )?;
            index
        };
        let index = self.begin(PARALLEL_SUPPORT)?;
        self.writer.write_u32(source_index)?;
        self.writer.write_real(parallel.distance())?;
        remember(&mut self.parallels, key, (parallel.clone(), index))?;
        Ok(index)
    }

    /// Writes a scalar, isolated root or projective image while retaining shared selections.
    fn parameter(&mut self, parameter: &BezierParameter2) -> SvgResult<u32> {
        let BezierParameter2::Algebraic(root) = parameter else {
            let BezierParameter2::Exact(value) = parameter else {
                unreachable!()
            };
            let index = self.begin(SCALAR_PARAMETER)?;
            self.writer.write_real(value)?;
            return Ok(index);
        };
        let key = std::ptr::from_ref(root.polynomial());
        if let Some((_, index)) = self.parameters.get(&key) {
            return Ok(*index);
        }
        let index = if let Some((source, numerator, denominator)) = root.source_chart() {
            let source = self.parameter(&BezierParameter2::Algebraic(source.clone()))?;
            let index = self.begin(PARAMETER_IMAGE)?;
            self.writer.write_u32(source)?;
            for value in numerator.iter().chain(denominator) {
                self.writer.write_real(value)?;
            }
            index
        } else {
            let index = self.begin(SELECTED_ROOT)?;
            self.writer.write_reals(root.polynomial().coefficients())?;
            self.writer.write_real(root.interval().start())?;
            self.writer.write_real(root.interval().end())?;
            index
        };
        remember(&mut self.parameters, key, (root.clone(), index))?;
        Ok(index)
    }
}

/// Checks whether the ascending range fits the legacy tag's closed unit chart.
fn in_unit_chart(start: &BezierParameter2, end: &BezierParameter2) -> SvgResult<bool> {
    use std::cmp::Ordering;
    let strict = &CurveContext::STRICT;
    Ok(certified(
        start.cmp_by_refinement_with_policy(&BezierParameter2::Exact(Real::zero()), strict),
    )? != Ordering::Less
        && certified(
            end.cmp_by_refinement_with_policy(&BezierParameter2::Exact(Real::one()), strict),
        )? != Ordering::Greater)
}

/// A graph node reconstructed from checked data. References below must resolve to the required kind.
enum Definition {
    /// Shared inputs for candidate verification.
    FidelityConstruction(
        /// Retained path, distance and verification settings.
        triomphe::Arc<crate::curve::ParallelFidelityConstruction2>,
    ),
    /// Source of one or more selected polynomial branches.
    PolynomialSource(
        /// Topology reconstructed from the defining polynomial.
        crate::PolynomialCurveSet2,
    ),
    /// A finite curve available to path roots or dependent constructions.
    Curve(
        /// Reconstructed geometry and its retained evidence.
        Curve2,
    ),
    /// An ordinary Bézier chart boundary.
    Parameter(
        /// Exact value or isolated root, possibly in a projective chart.
        BezierParameter2,
    ),
    /// An endpoint evaluated in a selected point’s field.
    QueryParameter(
        /// Retained scalar query and its dependencies.
        crate::CurveParameter2,
    ),
    /// A parallel support awaiting a finite restriction.
    Parallel(
        /// Signed distance and native source.
        BezierParallel2,
    ),
    /// A selected point consumed by chords, contacts or range endpoints.
    Point(
        /// Reconstructed point and defining relation.
        crate::CurvePoint2,
    ),
    /// Supporting line defined by two selected points.
    Chord(
        /// Shared oriented chord construction.
        crate::BezierAlgebraicChord2,
    ),
    /// A chord-normal displacement shared across point constructions.
    Displacement(
        /// Retained chord frame and signed displacement.
        crate::BezierAlgebraicChordParallelPoint2,
    ),
    /// A selected semicircle available to ranges and contact points.
    Circle(
        /// Reconstructed circle frame.
        crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
    ),
    /// A parameter belonging to one specific circle frame.
    CircleParameter {
        /// Owning support index, checked when the parameter is consumed.
        circle: u32,
        /// Scalar parameter or selected contact in the owning frame.
        parameter: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
    },
}

#[cfg(test)]
/// Leave room for simple coordinates and chord dependencies so tests
/// can refuse the next table or traversal allocation in isolation.
fn prepared() -> GraphWriter {
    let mut graph = GraphWriter::new(16384, 8);
    graph.writer.bytes.reserve(16384);
    graph.point_depths.reserve(16);
    graph.points.reserve(4);
    graph.chords.reserve(1);
    graph.retained_curves.reserve(1);
    graph
}

#[cfg(test)]
/// Require a refused graph allocation to keep its exact construction cause.
#[track_caller]
fn refused<T>(attempt: SvgResult<T>) {
    assert!(
        matches!(attempt, Err(SvgError::Exact(ExactCurveError::Blocked(blocker)))
        if blocker.reason() == crate::UncertaintyReason::StorageUnavailable
            && blocker.operation() == CurveOperation2::Construction)
    );
}

/// Register a previously unseen graph key after its definition is
/// complete. The stored owner, if any, can require separate allocation.
fn remember<K: Eq + std::hash::Hash, V>(
    table: &mut HashMap<K, V>,
    key: K,
    value: V,
) -> SvgResult<()> {
    if table.len() == table.capacity() {
        checked_storage(storage::reserve(1, |n| table.try_reserve(n)))?;
    }
    table.insert(key, value);
    Ok(())
}

/// Resolve ordered curve references directly into the path buffer.
/// Each validated index also identifies its dependency depth when
/// reading a construction. Root paths need only the curves.
fn read_curve_references(
    reader: &mut ExactReader<'_>,
    definitions: &[Definition],
    mut visit: impl FnMut(usize),
) -> SvgResult<Vec<Curve2>> {
    let count = reader.read_len()?;
    reader.check_collection_len(count, 4)?;
    let mut curves = checked_storage(storage::workspace(count))?;
    for _ in 0..count {
        let index = reader.read_len()?;
        let curve = curve_reference(definitions, index)?;
        visit(index);
        curves.push(curve.clone());
    }
    Ok(curves)
}

/// Resolves an earlier curve node or reports a malformed source reference.
fn curve_reference(definitions: &[Definition], index: usize) -> SvgResult<&Curve2> {
    match definitions.get(index) {
        Some(Definition::Curve(curve)) => Ok(curve),
        _ => Err(malformed(
            "exact path extension has an invalid source reference",
        )),
    }
}

/// Resolves an earlier scalar or algebraically selected Bézier parameter.
fn parameter_reference(definitions: &[Definition], index: usize) -> SvgResult<&BezierParameter2> {
    match definitions.get(index) {
        Some(Definition::Parameter(parameter)) => Ok(parameter),
        _ => Err(malformed(
            "exact path extension has an invalid parameter reference",
        )),
    }
}

/// Resolves either an ordinary Bézier parameter or a retained polynomial query.
fn scalar_parameter_reference(
    definitions: &[Definition],
    index: usize,
) -> SvgResult<crate::CurveParameter2> {
    match definitions.get(index) {
        Some(Definition::Parameter(parameter)) => Ok(parameter.clone().into()),
        Some(Definition::QueryParameter(parameter)) => Ok(parameter.clone()),
        _ => Err(malformed(
            "exact path extension has an invalid scalar parameter reference",
        )),
    }
}

/// Keep construction failures, including refused parallel owners, in the
/// exact geometry channel while decoding the graph.
fn construction_error(cause: crate::CurveError) -> SvgError {
    SvgError::Exact(ExactCurveError::invalid_unattributed(
        CurveOperation2::Construction,
        cause,
    ))
}

/// Publish a retained graph node only after its curve owners are reserved.
/// Both the encoder and decoder propagate storage failure through the exact error.
fn retained_curve<T>(fragment: T) -> SvgResult<Curve2>
where
    Curve2: TryFrom<T, Error = crate::CurveError>,
{
    Curve2::try_from(fragment).map_err(construction_error)
}

/// Preserves construction errors and requires a decided classification before publishing the value.
fn certified<T>(value: CurveResult<Classification<T>>) -> SvgResult<T> {
    let value = value.map_err(construction_error)?;
    ExactCurveError::decided(CurveOperation2::Construction, value).map_err(SvgError::Exact)
}

/// Validates the table, ordered roots and complete consumption before strict path assembly.
pub(super) fn decode_path(
    bytes: &[u8],
    max_bytes: usize,
    max_point_depth: usize,
    max_verification_depth: usize,
) -> SvgResult<CurvePath2> {
    let mut reader = ExactReader::new(bytes, max_bytes);
    if reader.take(MAGIC.len())? != MAGIC {
        return Err(malformed(
            "exact path extension has an invalid graph header",
        ));
    }
    let definitions = read_definitions(&mut reader, max_point_depth, max_verification_depth)?;
    let curves = read_curve_references(&mut reader, &definitions, |_| {})?;
    if !reader.is_empty() {
        return Err(malformed("exact path extension has trailing graph bytes"));
    }
    CurvePath2::try_new_raw(curves, &CurveContext::STRICT).map_err(SvgError::Exact)
}

/// Decode definitions once so references across boundary paths retain shared
/// source selections. Every node is checked, including unreferenced nodes.
fn read_definitions(
    reader: &mut ExactReader<'_>,
    max_point_depth: usize,
    max_verification_depth: usize,
) -> SvgResult<Vec<Definition>> {
    let count = reader.read_len()?;
    reader.check_collection_len(count, 1)?;
    let mut definitions = Vec::new();
    let mut point_depths: Vec<usize> = Vec::new();
    // Different distances on one serialized source retain one source owner.
    // Regularity belongs to each finite range, not to this unbounded recipe.
    let mut parallel_sources: HashMap<usize, BezierParallel2> = HashMap::new();
    for _ in 0..count {
        let mut point_depth = 0;
        let definition = match reader.read_u8()? {
            NATIVE_CURVE => Definition::Curve(reader.read_curve()?),
            HOMOGENEOUS_CIRCLE => {
                let curve = reader.read_curve()?;
                let Some(CurveGeometry2::RationalBezier(source)) = curve.geometry() else {
                    return Err(malformed(
                        "exact homogeneous circle requires a rational Bezier chart",
                    ));
                };
                let center = reader.read_point()?;
                let radius_squared = reader.read_real()?;
                let (implicit, circle) = certified(
                    source.checked_circle_support(center, radius_squared),
                )?
                .ok_or_else(|| malformed("exact circle certificate does not hold for its curve"))?;
                Definition::Curve(
                    source
                        .clone()
                        .with_implicit_quadratic_conic(implicit, Some(circle))
                        .try_into()
                        .map_err(|cause| {
                            super::native_error(crate::CurveFamily2::RationalBezier, cause)
                        })?,
                )
            }
            CIRCULAR_CONIC => {
                let curve = reader.read_curve()?;
                let Some(CurveGeometry2::RationalQuadraticBezier(conic)) = curve.geometry() else {
                    return Err(malformed(
                        "exact circle certificate requires a rational quadratic",
                    ));
                };
                let center = reader.read_point()?;
                let radius_squared = reader.read_real()?;
                let conic = certified(Ok(conic.with_checked_circle_certificate(
                    center,
                    radius_squared,
                    &CurveContext::STRICT,
                )))?
                .ok_or_else(|| malformed("exact circle certificate does not hold for its curve"))?;
                Definition::Curve(Curve2::try_from(conic).map_err(|cause| {
                    super::native_error(crate::CurveFamily2::RationalQuadraticBezier, cause)
                })?)
            }
            SCALAR_PARAMETER => Definition::Parameter(BezierParameter2::Exact(reader.read_real()?)),
            SELECTED_ROOT => {
                let coefficients = reader.read_reals()?;
                let polynomial =
                    certified(BezierParameterPolynomial::try_new_power_basis_with_policy(
                        coefficients,
                        &CurveContext::STRICT,
                    ))?;
                let lower = reader.read_real()?;
                let upper = reader.read_real()?;
                let interval = certified(BezierParameterInterval::try_new_with_policy(
                    lower,
                    upper,
                    &CurveContext::STRICT,
                ))?;
                let root = certified(BezierAlgebraicParameter2::try_isolate_with_policy(
                    polynomial,
                    interval,
                    &CurveContext::STRICT,
                ))?;
                Definition::Parameter(BezierParameter2::Algebraic(root))
            }
            PARAMETER_IMAGE => {
                let source = parameter_reference(&definitions, reader.read_len()?)?;
                let numerator = [reader.read_real()?, reader.read_real()?];
                let denominator = [reader.read_real()?, reader.read_real()?];
                Definition::Parameter(certified(source.projective_image_unbounded(
                    &numerator,
                    &denominator,
                    &CurveContext::STRICT,
                ))?)
            }
            SOURCE_RESTRICTION => {
                let source_index = reader.read_len()?;
                let source = curve_reference(&definitions, source_index)?;
                if source.geometry().is_none() {
                    return Err(malformed(
                        "exact path restriction must reference a native source",
                    ));
                }
                let start_index = reader.read_len()?;
                let end_index = reader.read_len()?;
                let start = scalar_parameter_reference(&definitions, start_index)?;
                let end = scalar_parameter_reference(&definitions, end_index)?;
                point_depth = point_depths[start_index]
                    .max(point_depths[end_index])
                    .max(point_depths[source_index]);
                let reversed = reader.read_bool()?;
                let range = certified(CurveParameterRange2::try_new_with_policy(
                    start,
                    end,
                    &CurveContext::STRICT,
                ))?;
                let curve = source.restrict_source(range).map_err(SvgError::Exact)?;
                Definition::Curve(if reversed {
                    curve
                        .reversed_raw(&CurveContext::STRICT)
                        .map_err(SvgError::Exact)?
                } else {
                    curve
                })
            }
            PARALLEL_SUPPORT => {
                let source_index = reader.read_len()?;
                let source = curve_reference(&definitions, source_index)?;
                let distance = reader.read_real()?;
                let parallel = if let Some(source) = parallel_sources.get(&source_index) {
                    source.with_distance(distance).map_err(construction_error)?
                } else {
                    let source = match source.geometry() {
                        Some(CurveGeometry2::QuadraticBezier(curve)) => {
                            BezierParallelSource2::Quadratic(curve.clone())
                        }
                        Some(CurveGeometry2::CubicBezier(curve)) => {
                            BezierParallelSource2::Cubic(curve.clone())
                        }
                        Some(CurveGeometry2::RationalBezier(curve)) => {
                            BezierParallelSource2::Rational(curve.clone())
                        }
                        _ => {
                            return Err(malformed(
                                "exact parallel must reference a native Bezier source",
                            ));
                        }
                    };
                    let parallel = BezierParallel2::from_source(source, distance)
                        .map_err(construction_error)?;
                    remember(&mut parallel_sources, source_index, parallel.clone())?;
                    parallel
                };
                Definition::Parallel(parallel)
            }
            PARALLEL_RANGE => {
                let parallel = match definitions.get(reader.read_len()?) {
                    Some(Definition::Parallel(parallel)) => parallel.clone(),
                    _ => return Err(malformed("exact path has an invalid parallel reference")),
                };
                let start = parameter_reference(&definitions, reader.read_len()?)?.clone();
                let end = parameter_reference(&definitions, reader.read_len()?)?.clone();
                let reversed = reader.read_bool()?;
                if certified(start.cmp_by_refinement_with_policy(&end, &CurveContext::STRICT))?
                    != std::cmp::Ordering::Less
                {
                    return Err(SvgError::Exact(ExactCurveError::invalid_unattributed(
                        CurveOperation2::Construction,
                        crate::CurveError::InvalidBezierRange,
                    )));
                }
                let range = BezierParameterRange2::new_validated(start, end);
                let curve = certified(Curve2::try_analytic_parallel_with_policy(
                    parallel,
                    range,
                    &CurveContext::STRICT,
                ))?;
                Definition::Curve(if reversed {
                    curve
                        .reversed_raw(&CurveContext::STRICT)
                        .map_err(SvgError::Exact)?
                } else {
                    curve
                })
            }
            tag @ (RETAINED_BEZIER | FINITE_BEZIER_RANGE) => {
                let source = curve_reference(&definitions, reader.read_len()?)?.geometry();
                let Some(
                    source @ (CurveGeometry2::QuadraticBezier(_)
                    | CurveGeometry2::CubicBezier(_)
                    | CurveGeometry2::RationalQuadraticBezier(_)
                    | CurveGeometry2::RationalBezier(_)),
                ) = source
                else {
                    return Err(malformed(
                        "exact retained Bezier range must reference a native Bezier source",
                    ));
                };
                let start_index = reader.read_len()?;
                let end_index = reader.read_len()?;
                let start = parameter_reference(&definitions, start_index)?;
                let end = parameter_reference(&definitions, end_index)?;
                point_depth = point_depths[start_index].max(point_depths[end_index]);
                let reversed = reader.read_bool()?;
                if certified(start.cmp_by_refinement_with_policy(end, &CurveContext::STRICT))?
                    != std::cmp::Ordering::Less
                    || (tag == RETAINED_BEZIER && !in_unit_chart(start, end)?)
                {
                    return Err(SvgError::Exact(ExactCurveError::invalid_unattributed(
                        CurveOperation2::Construction,
                        crate::CurveError::InvalidBezierRange,
                    )));
                }
                let (start, end) = if reversed { (end, start) } else { (start, end) };
                let range =
                    CurveParameterRange2::new_validated(start.clone().into(), end.clone().into());
                Definition::Curve(
                    Curve2::try_from_bezier_range_with_policy(
                        source.clone(),
                        range,
                        &CurveContext::STRICT,
                    )
                    .map_err(SvgError::Exact)?
                    .into_value(),
                )
            }
            selected_rational::RANGE => {
                let (curve, depth) = selected_rational::read_range(
                    reader,
                    &definitions,
                    &point_depths,
                    max_point_depth,
                )?;
                point_depth = depth;
                Definition::Curve(curve)
            }
            tag @ (points::COORDINATES
            | points::RATIONAL_POINT
            | points::RATIONAL_EXPRESSION
            | points::PARALLEL_POINT
            | points::CURVE_ENDPOINT
            | points::CHORD_SUPPORT
            | points::CHORD_RANGE
            | points::POLYNOMIAL_FIBER
            | points::RATIONAL_IMAGE
            | points::SIMILARITY_POINT
            | points::SUPPORTING_LINE_POINT
            | points::CHORD_DISPLACEMENT
            | points::DISPLACEMENT_POINT
            | points::CHORD_UNIT_TANGENT
            | points::SELECTED_POLYNOMIAL_ROOT
            | points::RATIONAL_QUERY_PAIR
            | points::QUERY_PARAMETER) => {
                let (definition, depth) = points::read_definition(
                    tag,
                    reader,
                    &definitions,
                    &point_depths,
                    max_point_depth,
                )?;
                point_depth = depth;
                definition
            }
            tag @ (circles::CHORD_NORMAL_CIRCLE
            | circles::PARALLEL_NORMAL_CIRCLE
            | circles::PARALLEL_NORMAL_CONTACT
            | circles::SCALAR_CIRCLE_PARAMETER
            | circles::CHORD_NORMAL_CONTACT
            | circles::CIRCLE_RANGE
            | circles::INCIDENT_CIRCLE_POINT) => {
                let (definition, depth) = circles::read_definition(
                    tag,
                    reader,
                    &definitions,
                    &point_depths,
                    max_point_depth,
                )?;
                point_depth = depth;
                definition
            }
            tag @ (polynomial::POLYNOMIAL_SOURCE | polynomial::POLYNOMIAL_BRANCH) => {
                let (definition, depth) =
                    polynomial::read_definition(tag, reader, &definitions, &point_depths)?;
                point_depth = depth;
                definition
            }
            tag @ (fidelity::CONSTRUCTION
            | fidelity::ROOT
            | fidelity::RESTRICTION
            | fidelity::REVERSAL
            | fidelity::SIMILARITY
            | fidelity::NATIVE_SPAN
            | fidelity::AFFINE) => {
                let (definition, depth) = fidelity::read_definition(
                    tag,
                    reader,
                    &definitions,
                    &point_depths,
                    max_point_depth,
                    max_verification_depth,
                )?;
                point_depth = depth;
                definition
            }
            tag => {
                return Err(SvgError::Unsupported(format!(
                    "unknown exact Hypercurve definition tag {tag}"
                )));
            }
        };
        checked_storage(storage::push(&mut definitions, definition))?;
        checked_storage(storage::push(&mut point_depths, point_depth))?;
    }
    Ok(definitions)
}

/// Compound boundaries use the existing definition graph with several roots.
/// No stored region role, winding result or validity flag is trusted on replay.
pub(super) fn encode_paths(
    paths: &[CurvePath2],
    max_bytes: usize,
    max_point_depth: usize,
) -> SvgResult<String> {
    let roots = paths.iter().try_fold(paths.len(), |count, path| {
        count
            .checked_add(path.curves().len())
            .ok_or_else(extension_overflow)
    })?;
    if roots > max_bytes / 4 {
        return Err(extension_overflow());
    }
    let mut graph = GraphWriter::new(max_bytes, max_point_depth);
    graph.writer.write_bytes(PATHS_MAGIC)?;
    graph.writer.write_len(0)?;
    let mut references = checked_storage(storage::workspace(paths.len()))?;
    for path in paths {
        references.push(graph.curve_references(path)?);
    }
    graph.writer.bytes[4..8].copy_from_slice(&graph.count.to_be_bytes());
    graph.writer.write_len(references.len())?;
    for path in references {
        graph.writer.write_len(path.len())?;
        for reference in path {
            graph.writer.write_u32(reference)?;
        }
    }
    encode_bytes(PATHS_PREFIX, &graph.writer.bytes)
}

/// Checks every boundary against one shared table and rejects trailing bytes.
pub(super) fn decode_paths(
    bytes: &[u8],
    max_bytes: usize,
    max_point_depth: usize,
    max_verification_depth: usize,
) -> SvgResult<Vec<CurvePath2>> {
    let mut reader = ExactReader::new(bytes, max_bytes);
    if reader.take(PATHS_MAGIC.len())? != PATHS_MAGIC {
        return Err(malformed(
            "exact path extension has an invalid compound graph header",
        ));
    }
    let definitions = read_definitions(&mut reader, max_point_depth, max_verification_depth)?;
    let paths = reader.read_list(4, |reader| {
        let curves = read_curve_references(reader, &definitions, |_| {})?;
        CurvePath2::try_new_raw(curves, &CurveContext::STRICT).map_err(SvgError::Exact)
    })?;
    if !reader.is_empty() {
        return Err(malformed(
            "exact path extension has trailing compound graph bytes",
        ));
    }
    Ok(paths)
}
