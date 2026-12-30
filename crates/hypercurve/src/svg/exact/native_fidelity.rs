//! Native fidelity interchange and scalar-free admission of its graph envelope.
use super::*;

/// Syntactic size of a native parallel-fidelity graph, before scalar decoding.
/// Counts include every definition and reference, including unused definitions.
/// These are admission units, not arithmetic-work or heap bounds.
#[derive(Clone, Copy, Debug, Default)]
pub struct NativeParallelFidelityShape2 {
    /// Definitions and explicit backwards graph-reference occurrences,
    /// including each use of shared chord supports and endpoints.
    pub records: usize,
    /// Largest degree charged for polynomial, rational or spline controls. Fixed lines and circles add zero.
    pub degree: usize,
    /// Control entries, separately encoded weights and knots. Each homogeneous
    /// control counts once, including its weight. A rational quadratic with three
    /// points and three separate weights costs six. Lines and circles add zero.
    pub geometry_elements: usize,
    /// Maximum recorded depth over definitions. Native supports have depth zero.
    /// A chord support, range or unit tangent inherits its deepest input.
    pub dependency_depth: usize,
}

impl Curve2 {
    /// Encode one native curve, its verified offset source and subsequent
    /// edits in a version-four graph. Native rational supports retain their
    /// circle certificates, including those on homogeneous controls.
    /// A source chord can retain its support, directed range and checked
    /// tangent when all its points are stored coordinate pairs.
    /// Selected outer restrictions require the general exact path format.
    /// The default extension and dependency limits apply. A refused
    /// graph buffer returns a construction blocker with `StorageUnavailable`.
    pub fn to_native_parallel_fidelity_definition(&self) -> SvgResult<String> {
        if self.geometry().is_none() || self.parallel_fidelity().is_none() {
            return Err(malformed(
                "native parallel fidelity requires an annotated native curve",
            ));
        }
        let options = crate::SvgOptions::default();
        let curves = checked_storage(storage::singleton(self.clone()))?;
        let path = CurvePath2::try_new(curves).map_err(SvgError::Exact)?;
        let encoded = graph::encode_path(
            &path,
            options.max_extension_bytes,
            options.max_point_definition_depth,
        )?;
        Self::inspect_native_parallel_fidelity_definition(&encoded, options.max_extension_bytes)?;
        Ok(encoded)
    }

    /// Rebuild one annotated native curve under strict predicates. Replay
    /// rechecks each circle and verifies the exact image or the fitted
    /// candidate against its immediate source. A historical qualification
    /// survives a successful proof. The reader supplies the verification
    /// depth independently of the stored construction request.
    ///
    /// A refused graph buffer, construction, source selection or receipt
    /// returns a construction blocker with `StorageUnavailable`. Replayed
    /// edits can also fail when a new step cannot be stored. Retry from
    /// the original text. The byte and depth limits do not bound scalar
    /// arithmetic or total memory.
    pub fn from_native_parallel_fidelity_definition(
        encoded: &str,
        options: crate::SvgOptions,
    ) -> SvgResult<Self> {
        let options = options.validate()?;
        let (bytes, _) = inspect(encoded, options.max_extension_bytes)?;
        let path = graph::decode_path(
            &bytes,
            options.max_extension_bytes,
            options.max_point_definition_depth,
            options.max_parallel_verification_depth,
        )?;
        let [curve] = path.curves() else {
            return Err(malformed("native fidelity requires exactly one output"));
        };
        if curve.geometry().is_none() || curve.parallel_fidelity().is_none() {
            return Err(malformed(
                "native fidelity requires a checked native output",
            ));
        }
        Ok(curve.clone())
    }

    /// Check framing, backward references and array sizes without
    /// decoding any scalar. A circle adds a center and squared radius to
    /// the wire data, with no extra controls. Inspection does not validate
    /// their values, the referenced types or the claimed offset.
    /// `max_bytes` limits decoded bytes. Refused byte or depth storage
    /// yields a construction blocker with `StorageUnavailable`.
    pub fn inspect_native_parallel_fidelity_definition(
        encoded: &str,
        max_bytes: usize,
    ) -> SvgResult<NativeParallelFidelityShape2> {
        inspect(encoded, max_bytes).map(|(_, shape)| shape)
    }
}

/// Keep the admitted bytes for strict replay so the reader need not
/// decode the hexadecimal payload again. Check even unused definitions.
fn inspect(encoded: &str, max_bytes: usize) -> SvgResult<(Vec<u8>, NativeParallelFidelityShape2)> {
    use graph::fidelity::{
        AFFINE, CONSTRUCTION, NATIVE_SPAN, RESTRICTION, REVERSAL, ROOT, SIMILARITY,
    };
    use graph::points::{CHORD_RANGE, CHORD_SUPPORT, CHORD_UNIT_TANGENT, COORDINATES};
    let hex = encoded
        .strip_prefix(graph::PREFIX)
        .ok_or_else(|| malformed("native fidelity graph version"))?;
    let bytes = decode_bytes(hex, max_bytes)?;
    let mut reader = ExactReader::new(&bytes, max_bytes);
    if reader.take(graph::MAGIC.len())? != graph::MAGIC {
        return Err(malformed("native fidelity graph header"));
    }
    let count = reader.read_len()?;
    reader.check_collection_len(count, 1)?;
    let mut depths = Vec::new();
    let mut shape = NativeParallelFidelityShape2::default();
    for _ in 0..count {
        shape.records += 1;
        let depth = match reader.read_u8()? {
            graph::NATIVE_CURVE => {
                native(&mut reader, &mut shape)?;
                0
            }
            graph::CIRCULAR_CONIC | graph::HOMOGENEOUS_CIRCLE => {
                native(&mut reader, &mut shape)?;
                reals(&mut reader, 3)?;
                0
            }
            COORDINATES => {
                reals(&mut reader, 2)?;
                0
            }
            tag @ (CHORD_SUPPORT | CHORD_RANGE) => {
                let mut depth = 0;
                let count = if tag == CHORD_SUPPORT { 2 } else { 3 };
                for _ in 0..count {
                    depth = depth.max(reference(&mut reader, &depths, &mut shape)?);
                }
                graph::points::read_axis(&mut reader)?;
                reader.read_bool()?;
                depth
            }
            CHORD_UNIT_TANGENT => {
                let depth = reference(&mut reader, &depths, &mut shape)?;
                reals(&mut reader, 2)?;
                depth
            }
            CONSTRUCTION => {
                let count = reader.read_len()?;
                reader.check_collection_len(count, 4)?;
                let mut depth = 0;
                for _ in 0..count {
                    depth = depth.max(reference(&mut reader, &depths, &mut shape)?);
                }
                reals(&mut reader, 1)?;
                reader.read_len()?;
                reader.read_bool()?;
                depth + 1
            }
            ROOT => {
                let a = reference(&mut reader, &depths, &mut shape)?;
                reader.read_len()?;
                let b = reference(&mut reader, &depths, &mut shape)?;
                reals(&mut reader, 2)?;
                reader.read_bool()?;
                reals(&mut reader, 1)?;
                a.max(b) + 1
            }
            tag @ (RESTRICTION | REVERSAL | SIMILARITY | NATIVE_SPAN | AFFINE) => {
                let depth = reference(&mut reader, &depths, &mut shape)?;
                match tag {
                    RESTRICTION => reals(&mut reader, 2)?,
                    REVERSAL => {}
                    SIMILARITY | AFFINE => reals(&mut reader, 6)?,
                    NATIVE_SPAN => {
                        reader.read_len()?;
                    }
                    _ => unreachable!(),
                };
                depth + 1
            }
            _ => {
                return Err(SvgError::Unsupported(
                    "non-native definition in parallel-fidelity envelope".into(),
                ));
            }
        };
        shape.dependency_depth = shape.dependency_depth.max(depth);
        checked_storage(storage::push(&mut depths, depth))?;
    }
    if reader.read_len()? != 1 {
        return Err(malformed("native fidelity requires one curve reference"));
    }
    reference(&mut reader, &depths, &mut shape)?;
    if !reader.is_empty() {
        return Err(malformed("trailing native fidelity bytes"));
    }
    Ok((bytes, shape))
}

/// Counts a backward reference and retrieves the depth of its previously scanned definition.
fn reference(
    reader: &mut ExactReader<'_>,
    depths: &[usize],
    shape: &mut NativeParallelFidelityShape2,
) -> SvgResult<usize> {
    let index = reader.read_len()?;
    shape.records += 1;
    depths
        .get(index)
        .copied()
        .ok_or_else(|| malformed("native fidelity reference is missing or forward"))
}
/// Skips counted scalar payloads within both the byte budget and the supplied record. Scalar values are decoded during replay.
fn reals(reader: &mut ExactReader<'_>, count: usize) -> SvgResult<()> {
    reader.check_collection_len(count, 4)?;
    for _ in 0..count {
        reader.read_scalar_bytes()?;
    }
    Ok(())
}
/// Charges one entry per group of `width` scalars after checking payload framing.
fn array(
    reader: &mut ExactReader<'_>,
    width: usize,
    shape: &mut NativeParallelFidelityShape2,
) -> SvgResult<usize> {
    let count = reader.read_len()?;
    reader.check_collection_len(count, width * 4)?;
    reals(reader, count * width)?;
    shape.geometry_elements += count;
    Ok(count)
}
/// Scans the support tag, charges its degree and control or knot counts, and checks optional fields without reconstructing geometry.
fn native(reader: &mut ExactReader<'_>, shape: &mut NativeParallelFidelityShape2) -> SvgResult<()> {
    match reader.read_u8()? {
        0 => reals(reader, 4)?,
        1 => {
            reals(reader, 6)?;
            reader.read_bool()?;
            if reader.read_bool()? {
                reals(reader, 1)?;
            }
        }
        2 => {
            reals(reader, 6)?;
            shape.degree = shape.degree.max(2);
            shape.geometry_elements += 3;
        }
        3 => {
            reals(reader, 8)?;
            shape.degree = shape.degree.max(3);
            shape.geometry_elements += 4;
        }
        4 => {
            reals(reader, 9)?;
            shape.degree = shape.degree.max(2);
            shape.geometry_elements += 6;
        }
        5 => {
            let n = array(reader, 3, shape)?;
            shape.degree = shape.degree.max(n.saturating_sub(1));
        }
        tag @ (6 | 7) => {
            shape.degree = shape.degree.max(reader.read_len()?);
            array(reader, if tag == 6 { 2 } else { 3 }, shape)?;
            array(reader, 1, shape)?;
            if reader.read_bool()? {
                reals(reader, 1)?;
            }
        }
        _ => return Err(malformed("unknown native support in fidelity envelope")),
    }
    Ok(())
}
