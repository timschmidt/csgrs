//! Exact SVG metadata for single paths and compound boundaries.
//!
//! An authored path can carry inline curve records (HCP3). A path with
//! shared definitions uses HCP4. Compound boundaries share one graph
//! across roots (HCP5). All three use this scalar and curve codec.
//! The byte limit counts binary payload bytes before hexadecimal expansion.
//! It does not bound scalar evaluation or the memory used by replay.

/// Inspect and replay native parallel-fidelity definitions shared with downstream interchange.
mod native_fidelity;
use super::{SvgError, SvgResult};
use crate::storage;
use crate::{
    CircularArc2, CubicBezier2, Curve2, CurveContext, CurveError, CurveFamily2, CurveGeometry2,
    CurveOperation2, CurvePath2, ExactCurveError, LineSeg2, NurbsCurve2, Point2,
    PolynomialSplineCurve2, QuadraticBezier2, RationalBezier2, RationalQuadraticBezier2, Real,
    SplinePeriodicity2,
};
/// Report the degree, element count and dependency depth used for native graph
/// admission.
pub use native_fidelity::NativeParallelFidelityShape2;
use std::fmt::Write;

/// Retain shared source selections and references for generated paths and compound regions.
mod graph;

/// Text discriminator for the authored single-path format.
const PREFIX: &str = "3:";
/// Binary header checked independently of the textual version.
const MAGIC: &[u8; 4] = b"HCP3";

/// Keep a refused codec allocation distinct from a configured byte or
/// depth limit. No partial document or curve is returned to the caller.
fn checked_storage<T>(value: crate::Classification<T>) -> SvgResult<T> {
    ExactCurveError::decided(CurveOperation2::Construction, value).map_err(SvgError::Exact)
}

/// Encode authored geometry directly. Dispatch restrictions, selected branches, parallels
/// and fidelity-bearing curves to the definition graph that can represent their sources.
pub(super) fn encode_path(
    path: &CurvePath2,
    max_bytes: usize,
    max_point_depth: usize,
) -> SvgResult<String> {
    if path.curves().iter().any(|curve| {
        curve.parallel_fidelity().is_some()
            || curve
                .geometry()
                .and_then(CurveGeometry2::retained_bezier_circle)
                .is_some()
            || curve.polynomial_branch().is_some()
            || curve.source_restriction().is_some()
            || curve.analytic_parallel().is_some()
            || matches!(curve.retained_fragment(),
                Some(crate::BezierSplitFragment2::SelectedFiber(fragment))
                    if fragment.rational_curve().is_some())
            || matches!(
                curve.retained_fragment(),
                Some(
                    crate::BezierSplitFragment2::RetainedBezier { .. }
                        | crate::BezierSplitFragment2::AlgebraicChord(_)
                        | crate::BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                )
            )
    }) {
        return graph::encode_path(path, max_bytes, max_point_depth);
    }
    let mut writer = ExactWriter::new(max_bytes);
    writer.write_bytes(MAGIC)?;
    writer.write_len(path.curves().len())?;
    for curve in path.curves() {
        writer.write_curve(curve.geometry().ok_or_else(|| {
            SvgError::Geometry("exact SVG metadata does not encode selected curve carriers".into())
        })?)?;
    }
    encode_bytes(PREFIX, &writer.bytes)
}

/// Reserve the prefix and two lowercase hex digits per byte before
/// formatting. A host length overflow is a storage failure.
fn encode_bytes(prefix: &str, bytes: &[u8]) -> SvgResult<String> {
    let len = bytes
        .len()
        .checked_mul(2)
        .and_then(|n| n.checked_add(prefix.len()))
        .ok_or_else(|| {
            SvgError::Exact(ExactCurveError::blocked_unattributed(
                CurveOperation2::Construction,
                crate::UncertaintyReason::StorageUnavailable,
            ))
        })?;
    let mut encoded = String::new();
    checked_storage(storage::reserve(len, |n| encoded.try_reserve_exact(n)))?;
    encoded.push_str(prefix);
    for byte in bytes {
        write!(&mut encoded, "{byte:02x}").expect("writing exact SVG metadata cannot fail");
    }
    Ok(encoded)
}

/// Encode all boundary paths in one compound graph so references can cross path roots.
pub(super) fn encode_paths(
    paths: &[CurvePath2],
    max_bytes: usize,
    max_point_depth: usize,
) -> SvgResult<String> {
    graph::encode_paths(paths, max_bytes, max_point_depth)
}

/// Read a compound graph or promote a decoded single path to a one-element collection.
/// Forward the caller’s byte, dependency-depth and fidelity-verification limits.
pub(super) fn decode_paths(
    encoded: &str,
    max_bytes: usize,
    max_point_depth: usize,
    max_verification_depth: usize,
) -> SvgResult<Vec<CurvePath2>> {
    if let Some(hex) = encoded.strip_prefix(graph::PATHS_PREFIX) {
        return graph::decode_paths(
            &decode_bytes(hex, max_bytes)?,
            max_bytes,
            max_point_depth,
            max_verification_depth,
        );
    }
    let path = decode_path(encoded, max_bytes, max_point_depth, max_verification_depth)?;
    checked_storage(storage::singleton(path))
}

/// Read one authored or graph path. Require the authored header, complete consumption
/// and strict endpoint connectivity before returning the reconstructed path.
pub(super) fn decode_path(
    encoded: &str,
    max_bytes: usize,
    max_point_depth: usize,
    max_verification_depth: usize,
) -> SvgResult<CurvePath2> {
    if let Some(hex) = encoded.strip_prefix(graph::PREFIX) {
        return graph::decode_path(
            &decode_bytes(hex, max_bytes)?,
            max_bytes,
            max_point_depth,
            max_verification_depth,
        );
    }
    let hex = encoded.strip_prefix(PREFIX).ok_or_else(|| {
        SvgError::Unsupported("unknown Hypercurve SVG path extension version".into())
    })?;
    let bytes = decode_bytes(hex, max_bytes)?;
    let mut reader = ExactReader::new(&bytes, max_bytes);
    if reader.take(MAGIC.len())? != MAGIC {
        return Err(malformed("exact path extension has an invalid header"));
    }
    let curves = reader.read_list(1, ExactReader::read_curve)?;
    if !reader.is_empty() {
        return Err(malformed("exact path extension has trailing bytes"));
    }
    CurvePath2::try_new_raw(curves, &CurveContext::STRICT).map_err(SvgError::Exact)
}

/// Decode pairs of hex digits within the binary byte limit. Reject odd lengths and invalid digits.
fn decode_bytes(hex: &str, max_bytes: usize) -> SvgResult<Vec<u8>> {
    if !hex.len().is_multiple_of(2) {
        return Err(malformed("exact path extension has odd hexadecimal length"));
    }
    if hex.len() / 2 > max_bytes {
        return Err(extension_overflow());
    }

    let mut bytes = checked_storage(storage::workspace(hex.len() / 2))?;
    for pair in hex.as_bytes().as_chunks::<2>().0 {
        let high = hex_digit(pair[0])?;
        let low = hex_digit(pair[1])?;
        bytes.push((high << 4) | low);
    }

    Ok(bytes)
}

/// Decode a single ASCII hexadecimal digit of either case, reporting malformed metadata.
fn hex_digit(byte: u8) -> SvgResult<u8> {
    match byte {
        b'0'..=b'9' => Ok(byte - b'0'),
        b'a'..=b'f' => Ok(byte - b'a' + 10),
        b'A'..=b'F' => Ok(byte - b'A' + 10),
        _ => Err(malformed(
            "exact path extension contains non-hexadecimal data",
        )),
    }
}

/// Retain a syntax or record-layout diagnostic in the SVG error.
fn malformed(detail: impl Into<String>) -> SvgError {
    SvgError::MalformedInput(detail.into())
}

/// Report that a size or collection check against the exact extension limit failed.
fn extension_overflow() -> SvgError {
    SvgError::SizeOverflow {
        limit: "configured exact-extension byte count",
    }
}

/// Accumulate one binary extension. Check each append before changing
/// the buffer. The caller discards an incomplete record on failure.
struct ExactWriter {
    /// Binary bytes emitted so far, before the hexadecimal expansion.
    bytes: Vec<u8>,
    /// Maximum binary extension size used for length checks.
    max_bytes: usize,
}

impl ExactWriter {
    /// Start an empty record stream with the supplied binary byte limit.
    fn new(max_bytes: usize) -> Self {
        Self {
            bytes: Vec::new(),
            max_bytes,
        }
    }

    /// Check the remaining wire budget before requesting more storage.
    /// The byte ceiling does not bound temporary scalar encodings.
    fn write_bytes(&mut self, bytes: &[u8]) -> SvgResult<()> {
        if bytes.len() > self.max_bytes.saturating_sub(self.bytes.len()) {
            return Err(extension_overflow());
        }
        checked_storage(storage::reserve_for_append(&mut self.bytes, bytes.len()))?;
        self.bytes.extend_from_slice(bytes);
        Ok(())
    }

    /// Append a one-byte tag or flag within the extension budget.
    fn write_u8(&mut self, value: u8) -> SvgResult<()> {
        self.write_bytes(&[value])
    }

    /// Append a big-endian count or reference within the extension budget.
    fn write_u32(&mut self, value: u32) -> SvgResult<()> {
        self.write_bytes(&value.to_be_bytes())
    }

    /// Encode a host count as a wire u32, reporting overflow before narrowing.
    fn write_len(&mut self, value: usize) -> SvgResult<()> {
        self.write_u32(value.try_into().map_err(|_| extension_overflow())?)
    }

    /// Emit zero for false and one for true.
    fn write_bool(&mut self, value: bool) -> SvgResult<()> {
        self.write_u8(u8::from(value))
    }

    /// Length-prefix the exact Hyperreal scalar encoding and account for its bytes.
    fn write_real(&mut self, value: &Real) -> SvgResult<()> {
        let bytes = value.to_bytes();
        self.write_len(bytes.len())?;
        self.write_bytes(&bytes)
    }

    /// Write the x coordinate followed by the y coordinate with their scalar definitions.
    fn write_point(&mut self, point: &Point2) -> SvgResult<()> {
        self.write_real(point.x())?;
        self.write_real(point.y())
    }

    /// Write the control count and each Bernstein (X, Y, W) triple, retaining zero weights.
    fn write_homogeneous_controls(
        &mut self,
        controls: &[crate::HomogeneousControl2],
    ) -> SvgResult<()> {
        self.write_len(controls.len())?;
        for control in controls {
            self.write_real(control.x())?;
            self.write_real(control.y())?;
            self.write_real(control.weight())?;
        }
        Ok(())
    }

    /// Length-prefix the ordered affine control points.
    fn write_points(&mut self, points: &[Point2]) -> SvgResult<()> {
        self.write_len(points.len())?;
        for point in points {
            self.write_point(point)?;
        }
        Ok(())
    }

    /// Length-prefix the ordered scalar sequence, including knot multiplicities.
    fn write_reals(&mut self, values: &[Real]) -> SvgResult<()> {
        self.write_len(values.len())?;
        for value in values {
            self.write_real(value)?;
        }
        Ok(())
    }

    /// Write the periodic flag and the exact period when present.
    fn write_periodicity(&mut self, periodicity: &SplinePeriodicity2) -> SvgResult<()> {
        match periodicity {
            SplinePeriodicity2::NonPeriodic => self.write_bool(false),
            SplinePeriodicity2::Periodic { period } => {
                self.write_bool(true)?;
                self.write_real(period)
            }
        }
    }

    /// Write the native family tag and its authoring data. Selected carriers need the graph encoder.
    /// For a circular arc retain both the center and the directed bulge when available.
    /// A sign change can allocate a scalar before encoding.
    fn write_curve(&mut self, curve: &CurveGeometry2) -> SvgResult<()> {
        match curve {
            CurveGeometry2::Line(line) => {
                self.write_u8(0)?;
                self.write_point(line.start())?;
                self.write_point(line.end())
            }
            CurveGeometry2::CircularArc(arc) => {
                self.write_u8(1)?;
                self.write_point(arc.start())?;
                self.write_point(arc.end())?;
                self.write_point(arc.center())?;
                self.write_bool(arc.is_clockwise())?;
                self.write_bool(arc.bulge().is_some())?;
                if let Some(bulge) = arc.bulge() {
                    self.write_real(&bulge.value())?;
                }
                Ok(())
            }
            CurveGeometry2::QuadraticBezier(curve) => {
                self.write_u8(2)?;
                self.write_point(curve.start())?;
                self.write_point(curve.control())?;
                self.write_point(curve.end())
            }
            CurveGeometry2::CubicBezier(curve) => {
                self.write_u8(3)?;
                self.write_point(curve.start())?;
                self.write_point(curve.control1())?;
                self.write_point(curve.control2())?;
                self.write_point(curve.end())
            }
            CurveGeometry2::RationalQuadraticBezier(curve) => {
                self.write_u8(4)?;
                for point in curve.control_points() {
                    self.write_point(point)?;
                }
                for weight in curve.weights() {
                    self.write_real(weight)?;
                }
                Ok(())
            }
            CurveGeometry2::RationalBezier(curve) => {
                self.write_u8(5)?;
                self.write_homogeneous_controls(curve.homogeneous_controls())?;
                Ok(())
            }
            CurveGeometry2::PolynomialBSpline(curve) => {
                self.write_u8(6)?;
                self.write_len(curve.degree())?;
                self.write_points(curve.control_points())?;
                self.write_reals(curve.knots())?;
                self.write_periodicity(curve.periodicity())
            }
            CurveGeometry2::Nurbs(curve) => {
                self.write_u8(7)?;
                self.write_len(curve.degree())?;
                self.write_homogeneous_controls(curve.homogeneous_controls())?;
                self.write_reals(curve.knots())?;
                self.write_periodicity(curve.periodicity())
            }
        }
    }
}

/// Read a borrowed binary payload in order. The byte limit and minimum record widths
/// constrain decoding separately from the work of replaying geometry.
struct ExactReader<'a> {
    /// Complete binary payload kept alive for slices returned by the reader.
    bytes: &'a [u8],
    /// Index of the next unread byte.
    position: usize,
    /// Maximum binary extension size used for length checks.
    max_bytes: usize,
}

impl<'a> ExactReader<'a> {
    /// Start at byte zero of the supplied payload with the caller’s collection limit.
    fn new(bytes: &'a [u8], max_bytes: usize) -> Self {
        Self {
            bytes,
            position: 0,
            max_bytes,
        }
    }

    /// Whether the cursor has consumed the entire payload.
    fn is_empty(&self) -> bool {
        self.position == self.bytes.len()
    }

    /// Number of bytes still available after the cursor.
    fn remaining(&self) -> usize {
        self.bytes.len() - self.position
    }

    /// Borrow the next count bytes, advancing only if the entire slice exists.
    fn take(&mut self, count: usize) -> SvgResult<&'a [u8]> {
        let end = self
            .position
            .checked_add(count)
            .filter(|end| *end <= self.bytes.len())
            .ok_or_else(|| malformed("exact path extension is truncated"))?;
        let output = &self.bytes[self.position..end];
        self.position = end;
        Ok(output)
    }

    /// Consume one byte or report truncation.
    fn read_u8(&mut self) -> SvgResult<u8> {
        Ok(self.take(1)?[0])
    }

    /// Read a four-byte big-endian count or reference.
    fn read_u32(&mut self) -> SvgResult<u32> {
        let bytes: [u8; 4] = self
            .take(4)?
            .try_into()
            .expect("four-byte exact metadata slice");
        Ok(u32::from_be_bytes(bytes))
    }

    /// Widen the unsigned wire count to the host indexing type.
    fn read_len(&mut self) -> SvgResult<usize> {
        Ok(self.read_u32()? as usize)
    }

    /// Checks the declared minimum against the remaining byte budget before reading elements.
    /// A declaration that fits the budget but lacks input bytes indicates a truncated record.
    fn check_collection_len(&self, count: usize, minimum_bytes: usize) -> SvgResult<()> {
        let required = count
            .checked_mul(minimum_bytes)
            .filter(|bytes| *bytes <= self.max_bytes.saturating_sub(self.position))
            .ok_or_else(extension_overflow)?;
        if required > self.remaining() {
            return Err(malformed("exact path extension is truncated"));
        }
        Ok(())
    }

    /// Decode the two canonical flag values and reject any other byte.
    fn read_bool(&mut self) -> SvgResult<bool> {
        match self.read_u8()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(malformed("exact path extension has an invalid boolean")),
        }
    }

    /// Borrows one length-prefixed scalar payload after checking its declared end.
    /// The fidelity inspector uses the same byte admission without decoding the scalar.
    fn read_scalar_bytes(&mut self) -> SvgResult<&'a [u8]> {
        let count = self.read_len()?;
        self.check_collection_len(count, 1)?;
        self.take(count)
    }

    /// Restore a length-prefixed Hyperreal. Undecided certificates and exhaustion retain
    /// their scalar error. Invalid scalar encodings report malformed metadata.
    fn read_real(&mut self) -> SvgResult<Real> {
        Real::from_bytes(self.read_scalar_bytes()?).map_err(|error| match error {
            hyperreal::Problem::UnknownCertificate | hyperreal::Problem::Exhausted => {
                SvgError::Scalar(error)
            }
            _ => malformed(format!("invalid exact coordinate: {error}")),
        })
    }

    /// Decode x then y before reserving the shared point. A refused owner
    /// blocks construction of the entire path or graph. Retry from the
    /// original payload because the reader has consumed both scalars.
    fn read_point(&mut self) -> SvgResult<Point2> {
        Point2::try_new(self.read_real()?, self.read_real()?).map_err(construction_error)
    }

    /// Check the minimum wire size before decoding. Grow the result
    /// only as elements validate so an untrusted count alone cannot
    /// request a full array of large scalar or curve objects.
    fn read_list<T>(
        &mut self,
        minimum_bytes: usize,
        mut read: impl FnMut(&mut Self) -> SvgResult<T>,
    ) -> SvgResult<Vec<T>> {
        let count = self.read_len()?;
        self.check_collection_len(count, minimum_bytes)?;
        let mut values = Vec::new();
        for _ in 0..count {
            checked_storage(storage::push(&mut values, read(self)?))?;
        }
        Ok(values)
    }

    /// Read the declared number of (X, Y, W) triples without dividing by their weights.
    fn read_homogeneous_controls(&mut self) -> SvgResult<Vec<crate::HomogeneousControl2>> {
        self.read_list(12, |r| {
            Ok(crate::HomogeneousControl2::new(
                r.read_real()?,
                r.read_real()?,
                r.read_real()?,
            ))
        })
    }

    /// Read the counted affine points after checking space for their scalar length prefixes.
    fn read_points(&mut self) -> SvgResult<Vec<Point2>> {
        self.read_list(8, Self::read_point)
    }

    /// Read the counted scalars after checking space for their length prefixes.
    fn read_reals(&mut self) -> SvgResult<Vec<Real>> {
        self.read_list(4, Self::read_real)
    }

    /// Read the optional period for validation by the owning spline constructor.
    fn read_periodicity(&mut self) -> SvgResult<SplinePeriodicity2> {
        Ok(if self.read_bool()? {
            SplinePeriodicity2::Periodic {
                period: self.read_real()?,
            }
        } else {
            SplinePeriodicity2::NonPeriodic
        })
    }

    /// Restore one tagged native support using its owning constructor. Preserve typed
    /// construction failures and check any retained circular bulge before publishing it.
    fn read_curve(&mut self) -> SvgResult<Curve2> {
        let curve = match self.read_u8()? {
            0 => CurveGeometry2::Line(
                LineSeg2::try_new(self.read_point()?, self.read_point()?)
                    .map_err(|cause| native_error(CurveFamily2::Line, cause))?,
            ),
            1 => {
                let start = self.read_point()?;
                let end = self.read_point()?;
                let center = self.read_point()?;
                let clockwise = self.read_bool()?;
                let bulge = self.read_bool()?.then(|| self.read_real()).transpose()?;
                if let Some(bulge) = &bulge {
                    validate_arc_bulge(&start, &end, &center, clockwise, bulge)?;
                }
                CurveGeometry2::CircularArc(
                    CircularArc2::try_from_center_with_bulge(
                        start,
                        end,
                        center,
                        clockwise,
                        bulge.as_ref().map(Into::into),
                    )
                    .map_err(|cause| native_error(CurveFamily2::CircularArc, cause))?,
                )
            }
            2 => CurveGeometry2::QuadraticBezier(QuadraticBezier2::new(
                self.read_point()?,
                self.read_point()?,
                self.read_point()?,
            )),
            3 => CurveGeometry2::CubicBezier(CubicBezier2::new(
                self.read_point()?,
                self.read_point()?,
                self.read_point()?,
                self.read_point()?,
            )),
            4 => {
                let points = [self.read_point()?, self.read_point()?, self.read_point()?];
                let weights = [self.read_real()?, self.read_real()?, self.read_real()?];
                CurveGeometry2::RationalQuadraticBezier(
                    RationalQuadraticBezier2::try_new(
                        points[0].clone(),
                        points[1].clone(),
                        points[2].clone(),
                        weights[0].clone(),
                        weights[1].clone(),
                        weights[2].clone(),
                    )
                    .map_err(|cause| native_error(CurveFamily2::RationalQuadraticBezier, cause))?,
                )
            }
            5 => {
                let controls = self.read_homogeneous_controls()?;
                let curve = RationalBezier2::from_homogeneous_controls_with_policy(
                    controls,
                    &CurveContext::STRICT,
                )
                .map_err(|cause| native_error(CurveFamily2::RationalBezier, cause))?;
                CurveGeometry2::RationalBezier(
                    ExactCurveError::decided_for(
                        CurveOperation2::Construction,
                        CurveFamily2::RationalBezier,
                        curve,
                    )
                    .map_err(SvgError::Exact)?,
                )
            }
            6 => {
                let degree = self.read_len()?;
                let points = self.read_points()?;
                let knots = self.read_reals()?;
                let periodicity = self.read_periodicity()?;
                CurveGeometry2::PolynomialBSpline(
                    PolynomialSplineCurve2::try_new_expanded_with_periodicity(
                        degree,
                        points,
                        knots,
                        periodicity,
                    )
                    .map_err(SvgError::Exact)?,
                )
            }
            7 => {
                let degree = self.read_len()?;
                let controls = self.read_homogeneous_controls()?;
                let knots = self.read_reals()?;
                let periodicity = self.read_periodicity()?;
                CurveGeometry2::Nurbs(
                    NurbsCurve2::from_homogeneous_raw(
                        degree,
                        controls,
                        knots,
                        periodicity,
                        &crate::CurveContext::STRICT,
                    )
                    .map_err(SvgError::Exact)?,
                )
            }
            tag => {
                return Err(SvgError::Unsupported(format!(
                    "unknown exact Hypercurve curve tag {tag}"
                )));
            }
        };
        let family = curve.family();
        Curve2::try_from(curve).map_err(|cause| native_error(family, cause))
    }
}

/// A shared point or graph record can precede the curve that uses it.
/// Preserve the exact cause without guessing the consuming family.
fn construction_error(cause: crate::CurveError) -> SvgError {
    SvgError::Exact(ExactCurveError::invalid_unattributed(
        CurveOperation2::Construction,
        cause,
    ))
}

/// Attribute a rejected native constructor to the curve family in the archive.
pub(super) fn native_error(family: CurveFamily2, cause: CurveError) -> SvgError {
    SvgError::Exact(ExactCurveError::invalid(
        CurveOperation2::Construction,
        family,
        cause,
    ))
}

/// A recorded bulge determines the center and traversal on its chord. Check
/// both before restoring it as evidence for signed area. Keep the recorded
/// scalar definitions on success so repeated interchange is deterministic.
fn validate_arc_bulge(
    start: &Point2,
    end: &Point2,
    center: &Point2,
    clockwise: bool,
    bulge: &Real,
) -> SvgResult<()> {
    let unknown = || {
        SvgError::Exact(ExactCurveError::blocked(
            CurveOperation2::Construction,
            CurveFamily2::CircularArc,
            crate::UncertaintyReason::RealSign,
        ))
    };
    if crate::segment::points_equal(start, end, &CurveContext::STRICT).ok_or_else(unknown)? {
        return Err(native_error(
            CurveFamily2::CircularArc,
            CurveError::ZeroLengthLine,
        ));
    }
    let arc =
        CircularArc2::from_bulge(start.clone(), end.clone(), bulge.clone()).map_err(|cause| {
            if cause == CurveError::AmbiguousBulge
                && crate::classify::real_sign(bulge, &CurveContext::STRICT).is_none()
            {
                unknown()
            } else {
                native_error(CurveFamily2::CircularArc, cause)
            }
        })?;
    if arc.is_clockwise() != clockwise
        || !crate::segment::points_equal(arc.center(), center, &CurveContext::STRICT)
            .ok_or_else(unknown)?
    {
        return Err(native_error(
            CurveFamily2::CircularArc,
            CurveError::InvalidArcSweep,
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    //! Check authored and graph records through the codec and public SVG import.
    use super::*;
    use crate::{
        CurveCertainty, CurveError, ExactCurveError, PredicatePolicy, import_svg_document,
    };

    /// Encode two native quadratics in a version-three stroke. The second starts
    /// at the given abscissa and the first ends at zero. Writing the individual
    /// curves lets the importer make its own decision about the join.
    fn two_quadratics(join: Real) -> String {
        let mut writer = ExactWriter::new(1_048_576);
        writer.bytes.extend_from_slice(MAGIC);
        writer.write_len(2).unwrap();
        for curve in [
            QuadraticBezier2::new(
                Point2::from_values(-2, 0),
                Point2::from_values(-1, 1),
                Point2::from_values(0, 0),
            ),
            QuadraticBezier2::new(
                Point2::new(join, Real::zero()),
                Point2::from_values(1, 1),
                Point2::from_values(2, 0),
            ),
        ] {
            writer
                .write_curve(&CurveGeometry2::QuadraticBezier(curve))
                .unwrap();
        }
        let exact = encode_bytes(PREFIX, &writer.bytes).unwrap();
        format!(
            r#"<svg><path fill="none" stroke="black" data-hypercurve-path="{exact}" d="M-2 0 Q-1 1 0 0 Q1 1 2 0"/></svg>"#
        )
    }

    /// A version-three stroke must prove each junction under either caller
    /// policy. Preserve distinct outcomes for equality, inequality and an
    /// unresolved exact identity without consuming an approximate terminal.
    #[test]
    fn legacy_stroke_replays_junctions_strictly_and_preserves_the_cause() {
        let unresolved = two_quadratics(crate::test_support::terminally_unresolved_zero());
        let disconnected = two_quadratics(Real::one());
        let connected = two_quadratics(Real::zero());
        for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
            let replay = crate::evaluate_under(policy, || import_svg_document(&unresolved));
            assert!(
                matches!(
                    replay.as_unverified(),
                    Err(SvgError::Exact(ExactCurveError::Blocked(_)))
                ),
                "unresolved join under {policy:?} completed or lost its typed blocker"
            );
            assert_eq!(replay.certainty(), CurveCertainty::Certified);
            let separated = crate::evaluate_under(policy, || import_svg_document(&disconnected));
            assert!(matches!(
                separated.certified().unwrap(),
                Err(SvgError::Exact(ExactCurveError::Invalid {
                    cause: CurveError::DisconnectedCurvePath,
                    ..
                }))
            ));
            let valid = crate::evaluate_under(policy, || import_svg_document(&connected));
            assert_eq!(
                valid.certified().unwrap().unwrap().paths()[0]
                    .curves()
                    .len(),
                2
            );
        }
    }

    /// Every quadratic control needs its own coordinate owner in both
    /// single-path encodings and the compound graph. A denied control must
    /// withhold the path, even after earlier controls have been decoded.
    #[test]
    fn native_coordinate_storage_retry() {
        let p = Point2::from_values;
        let curve = QuadraticBezier2::new(p(-2, 0), p(-1, 1), p(0, 0));
        let path = CurvePath2::try_new(vec![Curve2::try_from(curve).unwrap()]).unwrap();
        let paths = std::slice::from_ref(&path);
        for encoded in [
            encode_path(&path, 4096, 64).unwrap(),
            graph::encode_path(&path, 4096, 64).unwrap(),
            encode_paths(paths, 4096, 64).unwrap(),
        ] {
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                crate::evaluate_under(policy, || {
                    let decode = || decode_paths(&encoded, 4096, 64, 64);
                    for skip in 0..3 {
                        assert!(matches!(
                            Point2::refuse_storage(skip, decode),
                            Err(SvgError::Exact(ExactCurveError::Blocked(blocker)))
                                if blocker.operation() == CurveOperation2::Construction
                                    && blocker.reason() == crate::UncertaintyReason::StorageUnavailable
                        ));
                        let retry = decode().unwrap();
                        assert_eq!(retry.len(), 1);
                        assert_eq!(retry[0].curves(), path.curves());
                    }
                })
                .certified()
                .unwrap();
            }
        }
    }

    /// Native metadata records the directed coefficient independently
    /// of how many reversals preceded export. Reuse the decoded arc.
    #[test]
    fn signed_bulge_replay_preserves_direction() {
        let p = Point2::from_values;
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            crate::evaluate_under(policy, || {
                let b = (Real::from(7) / Real::from(11)).unwrap();
                let arc = CircularArc2::from_bulge(p(1, 0), p(4, 0), b.clone()).unwrap();
                let expected = CircularArc2::from_bulge(p(4, 0), p(1, 0), -b).unwrap();
                let encode = |a: CircularArc2| {
                    let path = CurvePath2::try_new(vec![Curve2::try_from(a).unwrap()]).unwrap();
                    encode_path(&path, 1_048_576, 64).unwrap()
                };
                let encoded = encode(arc.reversed().unwrap());
                assert_eq!(encoded, encode(expected.clone()));
                let path = decode_path(&encoded, 1_048_576, 256, 64).unwrap();
                let Some(CurveGeometry2::CircularArc(decoded)) = path.curves()[0].geometry() else {
                    panic!("expected a native arc")
                };
                assert_eq!(decoded, &expected);
                assert_eq!(decoded.reversed().unwrap(), arc);
                assert_eq!(encode_path(&path, 1_048_576, 64).unwrap(), encoded);
            })
            .certified()
            .unwrap();
        }
    }

    /// Two endpoints and a bulge determine a directed circular arc. A record
    /// that disagrees about its direction or center must not publish a different
    /// sweep to consumers of the bulge, including signed area.
    #[test]
    fn native_arc_replay_checks_bulge_against_center_and_traversal() {
        let start = Point2::from_values(1, 0);
        let end = Point2::from_values(-1, 0);
        for (bulge, clockwise, center_quarters, valid) in [
            (1, false, 0, true),
            (-1, true, 0, true),
            (2, false, 3, true),
            (-2, true, -3, true),
            (1, true, 0, false),
            (2, false, 0, false),
        ] {
            let mut writer = ExactWriter::new(1_048_576);
            writer.bytes.extend_from_slice(MAGIC);
            writer.write_len(1).unwrap();
            writer.write_u8(1).unwrap();
            writer.write_point(&start).unwrap();
            writer.write_point(&end).unwrap();
            writer
                .write_point(&Point2::new(
                    Real::zero(),
                    (Real::from(center_quarters) / Real::from(4)).unwrap(),
                ))
                .unwrap();
            writer.write_bool(clockwise).unwrap();
            writer.write_bool(true).unwrap();
            writer.write_real(&Real::from(bulge)).unwrap();
            let encoded = encode_bytes(PREFIX, &writer.bytes).unwrap();
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let replay =
                    crate::evaluate_under(policy, || decode_path(&encoded, 1_048_576, 256, 64))
                        .certified()
                        .unwrap();
                if valid {
                    let expected =
                        CircularArc2::from_bulge(start.clone(), end.clone(), bulge.into()).unwrap();
                    assert_eq!(
                        replay.unwrap().curves(),
                        &[Curve2::try_from(expected).unwrap()]
                    );
                } else {
                    assert!(
                        matches!(
                            replay,
                            Err(SvgError::Exact(ExactCurveError::Invalid {
                                cause: CurveError::InvalidArcSweep,
                                ..
                            }))
                        ),
                        "inconsistent bulge {bulge} and clockwise={clockwise}"
                    );
                }
            }
        }
    }

    /// Preserve the rational constructor's distinction between a zero endpoint
    /// weight, an undecided sign and an invalid number of controls.
    #[test]
    fn native_rational_replay_preserves_endpoint_and_layout_diagnostics() {
        use crate::{HomogeneousControl2, UncertaintyReason};

        for (weight, expected) in [
            (Real::zero(), UncertaintyReason::Boundary),
            (
                crate::test_support::terminally_unresolved_zero(),
                UncertaintyReason::RealSign,
            ),
        ] {
            let mut writer = ExactWriter::new(1_048_576);
            writer.write_u8(5).unwrap();
            writer
                .write_homogeneous_controls(&[
                    HomogeneousControl2::new(Real::one(), Real::zero(), weight),
                    HomogeneousControl2::new(Real::one(), Real::one(), Real::one()),
                ])
                .unwrap();
            let mut reader = ExactReader::new(&writer.bytes, writer.max_bytes);
            assert!(
                matches!(reader.read_curve(), Err(SvgError::Exact(ExactCurveError::Blocked(b)))
                if b.family() == Some(CurveFamily2::RationalBezier) && b.reason() == expected)
            );
        }
        let mut writer = ExactWriter::new(64);
        writer.write_u8(5).unwrap();
        writer.write_homogeneous_controls(&[]).unwrap();
        assert!(matches!(
            ExactReader::new(&writer.bytes, 64).read_curve(),
            Err(SvgError::Exact(ExactCurveError::Invalid {
                cause: CurveError::InvalidRationalBezier,
                ..
            }))
        ));
    }
}
