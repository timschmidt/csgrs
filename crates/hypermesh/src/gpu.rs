//! Explicit approximation adapters for GPU triangle buffers.
//!
//! Hypermesh keeps topology and native coordinates exact. This module owns the
//! deliberate boundary where exact render rows become finite `f32` or `f64`
//! vertex attributes and `u32` triangle-list indices suitable for graphics APIs.
//! Projection can round individual components. Supplied normals need not be
//! unit vectors. Buffer validation checks addressing and triangle-list length.
//! Required vector reservations report their native storage cause. These
//! reservations do not bound scalar evaluation or total allocator use.
//!
//! An asserted source signal blocks triangle normal construction. Attribute
//! projection checks each lane before and after conversion. Keep the signal
//! asserted until return. The checks cannot detect a transient pulse or
//! recover a lost signal from an earlier calculation.

use std::error::Error;
use std::fmt;

use hyperlattice::{Point3, Real};

use crate::TriangleMesh;
use crate::error::{HypermeshError, reserve_exact, reserve_more, reserved};
use crate::output::BooleanMeshResult;

/// One exact render vertex stored as `(position, normal)` rows.
pub type ExactGpuVertex = ([Real; 3], [Real; 3]);

/// Exact render rows with a GPU-compatible `u32` triangle-list index carrier.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExactGpuMeshBuffers {
    /// Exact position/normal vertex rows.
    pub vertices: Vec<ExactGpuVertex>,
    /// Flat triangle-list indices.
    pub indices: Vec<u32>,
}

impl ExactGpuMeshBuffers {
    /// Builds sequential exact vertex and index buffers from triangle rows.
    ///
    /// Vertices remain duplicated at triangle corners so authored flat-normal
    /// seams are preserved without a second position/normal index stream.
    /// Reserve initially from the iterator’s lower bound. Every yielded
    /// triangle consumes three consecutive indices and three owned rows.
    pub fn from_triangles(
        triangles: impl IntoIterator<Item = [ExactGpuVertex; 3]>,
    ) -> Result<Self, GpuMeshError> {
        Self::from_triangle_iterator(None, triangles.into_iter())
    }

    /// Build sequential exact buffers with an advisory triangle count. A
    /// known iterator upper bound caps the request. An unrepresentable hint
    /// or a refused speculative allocation leaves growth to the actual rows.
    pub fn from_triangles_with_capacity(
        triangle_capacity: usize,
        triangles: impl IntoIterator<Item = [ExactGpuVertex; 3]>,
    ) -> Result<Self, GpuMeshError> {
        Self::from_triangle_iterator(Some(triangle_capacity), triangles.into_iter())
    }

    /// Lift authored corner rows into the same checked index builder as derived normals.
    fn from_triangle_iterator(
        triangle_capacity: Option<usize>,
        triangles: impl Iterator<Item = [ExactGpuVertex; 3]>,
    ) -> Result<Self, GpuMeshError> {
        let lower = triangles.size_hint().0;
        // Each corner gets a distinct index. The largest number of rows
        // divisible by three that fits in the u32 index space is u32::MAX.
        if lower > u32::MAX as usize / 3 {
            return Err(GpuMeshError::VertexCountExceededU32);
        }
        Self::from_fallible_triangle_iterator(triangle_capacity.unwrap_or(lower), triangles.map(Ok))
    }

    /// Allocate for known rows or attempt an advisory reservation. Grow both
    /// tables fallibly for each actual triangle before publishing its corners.
    fn from_fallible_triangle_iterator(
        triangle_capacity: usize,
        triangles: impl Iterator<Item = Result<[ExactGpuVertex; 3], GpuMeshError>>,
    ) -> Result<Self, GpuMeshError> {
        let triangles = triangles.into_iter();
        let (lower, upper) = triangles.size_hint();
        let hint = triangle_capacity.min(upper.unwrap_or(triangle_capacity));
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        if let Some(count) = hint.checked_mul(3).filter(|&n| u32::try_from(n).is_ok()) {
            if hint <= lower {
                reserve_exact(&mut vertices, count, "exact GPU vertices")
                    .map_err(GpuMeshError::BufferStorage)?;
                reserve_exact(&mut indices, count, "exact GPU indices")
                    .map_err(GpuMeshError::BufferStorage)?;
            } else {
                // The stream may be shorter. Refusal of a speculative allocation
                // says nothing about whether the yielded rows will fit.
                let _ = vertices.try_reserve_exact(count);
                let _ = indices.try_reserve_exact(count);
            }
        }
        for triangle in triangles {
            let triangle = triangle?;
            let base =
                u32::try_from(vertices.len()).map_err(|_| GpuMeshError::VertexCountExceededU32)?;
            let second = base
                .checked_add(1)
                .ok_or(GpuMeshError::VertexCountExceededU32)?;
            let third = base
                .checked_add(2)
                .ok_or(GpuMeshError::VertexCountExceededU32)?;
            reserve_more(&mut vertices, 3, "exact GPU vertices")
                .map_err(GpuMeshError::BufferStorage)?;
            reserve_more(&mut indices, 3, "exact GPU indices")
                .map_err(GpuMeshError::BufferStorage)?;
            vertices.extend(triangle);
            indices.extend([base, second, third]);
        }

        Ok(Self { vertices, indices })
    }

    /// Approximates every exact attribute as finite `f32` values.
    pub fn try_approximate_f32(&self) -> Result<GpuMeshBuffersF32, GpuMeshError> {
        approximate_gpu_mesh_f32(&self.vertices, &self.indices)
    }

    /// Approximates every exact attribute as finite `f64` values.
    pub fn try_approximate_f64(&self) -> Result<GpuMeshBuffersF64, GpuMeshError> {
        approximate_gpu_mesh_f64(&self.vertices, &self.indices)
    }
}

/// Backend-neutral binary32 GPU buffers using triangle-list topology.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GpuMeshBuffersF32 {
    /// Finite binary32 positions.
    pub positions: Vec<[f32; 3]>,
    /// Finite binary32 normals.
    pub normals: Vec<[f32; 3]>,
    /// Flat `u32` triangle-list indices.
    pub indices: Vec<u32>,
}

/// Backend-neutral binary64 GPU buffers using triangle-list topology.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GpuMeshBuffersF64 {
    /// Finite binary64 positions.
    pub positions: Vec<[f64; 3]>,
    /// Finite binary64 normals.
    pub normals: Vec<[f64; 3]>,
    /// Flat `u32` triangle-list indices.
    pub indices: Vec<u32>,
}

/// Interleaved finite binary32 GPU buffers.
///
/// This layout avoids a second position/normal merge for consumers whose
/// vertex type stores both attributes together.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct InterleavedGpuMeshBuffersF32 {
    /// Finite `(position, normal)` vertex rows.
    pub vertices: Vec<([f32; 3], [f32; 3])>,
    /// Flat triangle-list indices.
    pub indices: Vec<u32>,
}

/// Interleaved finite binary64 GPU buffers.
///
/// This is the binary64 counterpart of [`InterleavedGpuMeshBuffersF32`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct InterleavedGpuMeshBuffersF64 {
    /// Finite `(position, normal)` vertex rows.
    pub vertices: Vec<([f64; 3], [f64; 3])>,
    /// Flat triangle-list indices.
    pub indices: Vec<u32>,
}

/// Vertex attribute selected while crossing the GPU approximation boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GpuVertexAttribute {
    /// Position coordinate.
    Position,
    /// Normal coordinate.
    Normal,
}

/// Failure while constructing or approximating GPU mesh buffers.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GpuMeshError {
    /// A required output table exceeded the addressable size or its allocator
    /// refused the reservation. The native diagnostic identifies the table.
    BufferStorage(
        /// Native capacity overflow or reservation failure, including its allocator cause.
        HypermeshError,
    ),
    /// The exact vertex stream cannot be represented by `u32` indices.
    VertexCountExceededU32,
    /// The flat index stream does not contain complete triangles.
    IndexCountNotTriangleList {
        /// Number of entries in the flat index stream.
        index_count: usize,
    },
    /// A supplied index does not address the supplied vertex stream.
    IndexOutOfBounds {
        /// Offset in the flat index stream.
        index_offset: usize,
        /// Invalid vertex index.
        index: u32,
        /// Number of available vertices.
        vertex_count: usize,
    },
    /// A triangle soup index does not address its exact vertex stream.
    SourceTriangleIndexOutOfBounds {
        /// Offset of the triangle in the soup.
        triangle: usize,
        /// Corner within the triangle.
        corner: usize,
        /// Invalid source vertex index.
        index: usize,
        /// Number of available source vertices.
        vertex_count: usize,
    },
    /// An exact triangle is degenerate and has no unit normal.
    TriangleNormalUnavailable {
        /// Offset of the triangle in the source mesh.
        triangle: usize,
    },
    /// The normal's nonzero length could not be certified under strict policy.
    TriangleNormalUndecided {
        /// Offset of the triangle in the source mesh.
        triangle: usize,
    },
    /// Normal construction failed. An observed stop on a source coordinate
    /// reports [`hyperreal::Problem::Cancelled`] even for an exact direction.
    TriangleNormalFailed {
        /// Offset of the triangle in the source mesh.
        triangle: usize,
        /// Original scalar failure, including resource exhaustion.
        source: hyperreal::Problem,
    },
    /// A scalar stop request prevented publication of a projected attribute.
    AttributeProjectionCancelled {
        /// Vertex being projected when cancellation was observed.
        vertex: usize,
        /// Position or normal containing the interrupted coordinate.
        attribute: GpuVertexAttribute,
    },
    /// A coordinate failed finite projection without an observed cancellation.
    AttributeApproximationFailed {
        /// Vertex containing the attribute.
        vertex: usize,
        /// Attribute that failed conversion.
        attribute: GpuVertexAttribute,
    },
}

impl fmt::Display for GpuMeshError {
    /// Describe the first failed validation, scalar conversion or buffer reservation.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BufferStorage(source) => source.fmt(formatter),
            Self::VertexCountExceededU32 => {
                formatter.write_str("GPU vertex count exceeds the u32 index range")
            }
            Self::IndexCountNotTriangleList { index_count } => write!(
                formatter,
                "GPU triangle-list index stream contains {index_count} entries, which is not divisible by three"
            ),
            Self::IndexOutOfBounds {
                index_offset,
                index,
                vertex_count,
            } => write!(
                formatter,
                "GPU index {index} at offset {index_offset} does not address any of {vertex_count} vertices"
            ),
            Self::SourceTriangleIndexOutOfBounds {
                triangle,
                corner,
                index,
                vertex_count,
            } => write!(
                formatter,
                "triangle {triangle} corner {corner} references source vertex {index}, but only {vertex_count} vertices exist"
            ),
            Self::TriangleNormalUnavailable { triangle }
            | Self::TriangleNormalUndecided { triangle } => {
                write!(
                    formatter,
                    "triangle {triangle} has no certifiable unit normal"
                )
            }
            Self::TriangleNormalFailed { triangle, source } => {
                write!(
                    formatter,
                    "triangle {triangle} normal construction failed: {source}"
                )
            }
            Self::AttributeProjectionCancelled { vertex, attribute } => write!(
                formatter,
                "GPU {attribute:?} projection for vertex {vertex} was cancelled"
            ),
            Self::AttributeApproximationFailed { vertex, attribute } => {
                write!(
                    formatter,
                    "GPU {attribute:?} row for vertex {vertex} is not representable as the requested finite floating-point type"
                )
            }
        }
    }
}

impl Error for GpuMeshError {
    /// Expose the native storage or scalar error when one was returned.
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::TriangleNormalFailed { source, .. } => Some(source),
            Self::BufferStorage(source) => Some(source),
            _ => None,
        }
    }
}

/// Validate the index stream, then project all attributes to finite binary32.
/// Preserve vertex order, supplied normals and triangle indices. Report
/// cancellation or overflow at the first affected vertex and attribute.
pub fn approximate_gpu_mesh_f32(
    vertices: &[ExactGpuVertex],
    indices: &[u32],
) -> Result<GpuMeshBuffersF32, GpuMeshError> {
    validate_indices(vertices.len(), indices)?;
    let (positions, normals) = try_approximate_rows(vertices, Real::to_f32_lossy)?;
    Ok(GpuMeshBuffersF32 {
        positions,
        normals,
        indices: copy_gpu_indices(indices)?,
    })
}

/// Validate the index stream, then project all attributes to finite binary64.
/// Report cancellation or overflow by source vertex and position/normal role.
pub fn approximate_gpu_mesh_f64(
    vertices: &[ExactGpuVertex],
    indices: &[u32],
) -> Result<GpuMeshBuffersF64, GpuMeshError> {
    validate_indices(vertices.len(), indices)?;
    let (positions, normals) = try_approximate_rows(vertices, Real::to_f64_lossy)?;
    Ok(GpuMeshBuffersF64 {
        positions,
        normals,
        indices: copy_gpu_indices(indices)?,
    })
}

/// Approximates exact render rows directly into interleaved finite `f32`
/// vertices, avoiding temporary separate position and normal buffers.
/// Check indices first. Cancellation and overflow identify the first
/// affected vertex and attribute, in the same order as split buffers.
pub fn approximate_interleaved_gpu_mesh_f32(
    vertices: &[ExactGpuVertex],
    indices: &[u32],
) -> Result<InterleavedGpuMeshBuffersF32, GpuMeshError> {
    validate_indices(vertices.len(), indices)?;
    Ok(InterleavedGpuMeshBuffersF32 {
        vertices: try_approximate_interleaved_rows(vertices, Real::to_f32_lossy)?,
        indices: copy_gpu_indices(indices)?,
    })
}

/// Approximates exact render rows directly into interleaved finite `f64`
/// vertices, avoiding temporary separate position and normal buffers.
/// Check indices first. Cancellation and overflow identify the first
/// affected vertex and attribute, in the same order as split buffers.
pub fn approximate_interleaved_gpu_mesh_f64(
    vertices: &[ExactGpuVertex],
    indices: &[u32],
) -> Result<InterleavedGpuMeshBuffersF64, GpuMeshError> {
    validate_indices(vertices.len(), indices)?;
    Ok(InterleavedGpuMeshBuffersF64 {
        vertices: try_approximate_interleaved_rows(vertices, Real::to_f64_lossy)?,
        indices: copy_gpu_indices(indices)?,
    })
}

impl BooleanMeshResult {
    /// Builds exact flat-shaded render rows from this result and its batch's
    /// shared vertex arena. Validate every referenced index before deriving
    /// normals. This exports the stored boundary triangles even when the
    /// unbounded exterior is inside. Per-triangle source records are unused.
    /// A stop observed on a referenced point blocks normal construction.
    /// Clear the signal before retrying the same batch.
    pub fn to_exact_gpu_mesh_buffers(
        &self,
        vertices: &[Point3],
    ) -> Result<ExactGpuMeshBuffers, GpuMeshError> {
        for (triangle_offset, triangle) in self.triangles.iter().enumerate() {
            for (corner, &index) in triangle.iter().enumerate() {
                if index as usize >= vertices.len() {
                    return Err(GpuMeshError::SourceTriangleIndexOutOfBounds {
                        triangle: triangle_offset,
                        corner,
                        index: index as usize,
                        vertex_count: vertices.len(),
                    });
                }
            }
        }

        let triangles = self
            .triangles
            .iter()
            .enumerate()
            .map(|(triangle_index, triangle)| {
                let [a, b, c] = triangle.map(|index| vertices[index as usize].clone());
                exact_gpu_triangle(triangle_index, a, b, c)
            });
        ExactGpuMeshBuffers::from_fallible_triangle_iterator(self.triangles.len(), triangles)
    }

    /// Derives exact flat normals, then projects to finite binary32 buffers from this exact triangle soup.
    pub fn try_to_gpu_mesh_f32(
        &self,
        vertices: &[Point3],
    ) -> Result<GpuMeshBuffersF32, GpuMeshError> {
        self.to_exact_gpu_mesh_buffers(vertices)?
            .try_approximate_f32()
    }

    /// Derives exact flat normals, then projects to finite binary64 buffers from this exact triangle soup.
    pub fn try_to_gpu_mesh_f64(
        &self,
        vertices: &[Point3],
    ) -> Result<GpuMeshBuffersF64, GpuMeshError> {
        self.to_exact_gpu_mesh_buffers(vertices)?
            .try_approximate_f64()
    }
}

impl TriangleMesh {
    /// Builds caller-owned exact flat-shaded render rows and `u32` indices.
    ///
    /// Derived buffers are intentionally not retained by the exact mesh
    /// carrier. Renderers that reuse them keep the returned value.
    /// Validate all indices first. A source stop observed during normal
    /// construction reports the triangle and [`hyperreal::Problem::Cancelled`].
    /// Keep a stop asserted until return. No partial rows escape on error.
    pub fn to_exact_gpu_mesh_buffers(&self) -> Result<ExactGpuMeshBuffers, GpuMeshError> {
        for (triangle_offset, triangle) in self.triangles.iter().enumerate() {
            for (corner, index) in triangle.indices().into_iter().enumerate() {
                if index >= self.positions.len() {
                    return Err(GpuMeshError::SourceTriangleIndexOutOfBounds {
                        triangle: triangle_offset,
                        corner,
                        index,
                        vertex_count: self.positions.len(),
                    });
                }
            }
        }
        let triangles = self
            .triangles
            .iter()
            .enumerate()
            .map(|(triangle_index, triangle)| {
                let [a, b, c] = triangle
                    .indices()
                    .map(|index| self.positions[index].clone());
                exact_gpu_triangle(triangle_index, a, b, c)
            });
        ExactGpuMeshBuffers::from_fallible_triangle_iterator(self.triangles.len(), triangles)
    }

    /// Derives exact flat normals, then projects to finite binary32 buffers from native exact rows.
    pub fn try_to_gpu_mesh_f32(&self) -> Result<GpuMeshBuffersF32, GpuMeshError> {
        self.to_exact_gpu_mesh_buffers()?.try_approximate_f32()
    }

    /// Derives exact flat normals, then projects to finite binary64 buffers from native exact rows.
    pub fn try_to_gpu_mesh_f64(&self) -> Result<GpuMeshBuffersF64, GpuMeshError> {
        self.to_exact_gpu_mesh_buffers()?.try_approximate_f64()
    }
}

/// Derive one shared unit normal from the oriented edge cross product.
/// A structurally undecided length gets one strict squared-length decision.
/// Preserve degeneracy, undecidability and scalar failure as distinct outcomes.
fn exact_gpu_triangle(
    triangle: usize,
    a: Point3,
    b: Point3,
    c: Point3,
) -> Result<[ExactGpuVertex; 3], GpuMeshError> {
    let check_sources = || {
        for point in [&a, &b, &c] {
            if point.x.is_aborted() || point.y.is_aborted() || point.z.is_aborted() {
                return Err(GpuMeshError::TriangleNormalFailed {
                    triangle,
                    source: hyperreal::Problem::Cancelled,
                });
            }
        }
        Ok(())
    };
    check_sources()?;
    let cross = (&b - &a).cross(&(&c - &a));
    let normal = match cross.normalize_checked() {
        Ok(normal) => normal,
        Err(hyperreal::Problem::DivideByZero) => {
            return Err(GpuMeshError::TriangleNormalUnavailable { triangle });
        }
        // Structural facts cannot show that trigonometric or other computable
        // coordinates are nonzero, so certify the squared length by bounded
        // exact refinement before normalizing. A degenerate
        // triangle must remain distinguishable from an undecided one.
        Err(hyperreal::Problem::UnknownZero | hyperreal::Problem::UnknownCertificate) => {
            match hyperlimit::compare_reals(
                &cross.dot(&cross),
                &Real::zero(),
                hyperlimit::PredicatePolicy::STRICT,
            )
            .value()
            {
                Some(std::cmp::Ordering::Greater) => cross
                    .normalize()
                    .map_err(|source| GpuMeshError::TriangleNormalFailed { triangle, source })?,
                Some(_) => return Err(GpuMeshError::TriangleNormalUnavailable { triangle }),
                None => return Err(GpuMeshError::TriangleNormalUndecided { triangle }),
            }
        }
        Err(source) => return Err(GpuMeshError::TriangleNormalFailed { triangle, source }),
    };
    // Derived scalars need not retain every operand's signal.
    check_sources()?;
    let normal = [
        normal.0[0].clone(),
        normal.0[1].clone(),
        normal.0[2].clone(),
    ];
    Ok([
        (point_row(a), normal.clone()),
        (point_row(b), normal.clone()),
        (point_row(c), normal),
    ])
}

/// Move an exact position into GPU attribute order without projecting it.
fn point_row(point: Point3) -> [Real; 3] {
    [point.x, point.y, point.z]
}

/// Convert in XYZ order, checking for a stop around each lossy read.
/// An interrupted read may return a finite placeholder or no value.
#[inline]
fn try_approximate_row<T: Copy>(
    row: &[Real; 3],
    approximate: impl Fn(&Real) -> Option<T>,
    vertex: usize,
    attribute: GpuVertexAttribute,
) -> Result<[T; 3], GpuMeshError> {
    let lane = |value: &Real| {
        let cancelled = GpuMeshError::AttributeProjectionCancelled { vertex, attribute };
        if value.is_aborted() {
            return Err(cancelled);
        }
        let result = approximate(value);
        if value.is_aborted() {
            return Err(cancelled);
        }
        result.ok_or(GpuMeshError::AttributeApproximationFailed { vertex, attribute })
    };
    Ok([lane(&row[0])?, lane(&row[1])?, lane(&row[2])?])
}

/// Produce parallel attribute tables. At each vertex, convert the position
/// before the normal so the reported source row and attribute are stable.
fn try_approximate_rows<T: Copy>(
    vertices: &[ExactGpuVertex],
    approximate: impl Fn(&Real) -> Option<T> + Copy,
) -> Result<(Vec<[T; 3]>, Vec<[T; 3]>), GpuMeshError> {
    let mut positions =
        reserved(vertices.len(), "GPU positions").map_err(GpuMeshError::BufferStorage)?;
    let mut normals =
        reserved(vertices.len(), "GPU normals").map_err(GpuMeshError::BufferStorage)?;

    for (vertex, (position, normal)) in vertices.iter().enumerate() {
        positions.push(try_approximate_row(
            position,
            approximate,
            vertex,
            GpuVertexAttribute::Position,
        )?);
        normals.push(try_approximate_row(
            normal,
            approximate,
            vertex,
            GpuVertexAttribute::Normal,
        )?);
    }

    Ok((positions, normals))
}

/// Write each converted position and normal directly into a single table,
/// using the same position-first error order as the split layout.
#[inline]
fn try_approximate_interleaved_rows<T: Copy>(
    vertices: &[ExactGpuVertex],
    approximate: impl Fn(&Real) -> Option<T> + Copy,
) -> Result<Vec<([T; 3], [T; 3])>, GpuMeshError> {
    let mut approximated = reserved(vertices.len(), "interleaved GPU vertices")
        .map_err(GpuMeshError::BufferStorage)?;
    for (vertex, (position, normal)) in vertices.iter().enumerate() {
        let position =
            try_approximate_row(position, approximate, vertex, GpuVertexAttribute::Position)?;
        let normal = try_approximate_row(normal, approximate, vertex, GpuVertexAttribute::Normal)?;
        approximated.push((position, normal));
    }
    Ok(approximated)
}

/// Copy a validated index stream into a separately owned, fallibly reserved buffer.
fn copy_gpu_indices(indices: &[u32]) -> Result<Vec<u32>, GpuMeshError> {
    let mut owned = reserved(indices.len(), "GPU indices").map_err(GpuMeshError::BufferStorage)?;
    owned.extend_from_slice(indices);
    Ok(owned)
}

/// Check triangle-list length, then report the offset and value of the first
/// index that cannot address the vertex table. Empty index streams are valid.
fn validate_indices(vertex_count: usize, indices: &[u32]) -> Result<(), GpuMeshError> {
    if !indices.len().is_multiple_of(3) {
        return Err(GpuMeshError::IndexCountNotTriangleList {
            index_count: indices.len(),
        });
    }
    for (index_offset, &index) in indices.iter().enumerate() {
        if usize::try_from(index).map_or(true, |index| index >= vertex_count) {
            return Err(GpuMeshError::IndexOutOfBounds {
                index_offset,
                index,
                vertex_count,
            });
        }
    }
    Ok(())
}

/// Exact row assembly, source validation, normal certainty and finite projection regressions.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BooleanMeshResult, Triangle};

    /// Convert an integer position and authored normal into exact render rows.
    fn exact_vertex(position: [i64; 3], normal: [i64; 3]) -> ExactGpuVertex {
        (position.map(Real::from), normal.map(Real::from))
    }

    /// Cancellation is distinct from an unrepresentable lane. Both
    /// layouts preserve the row and attribute. Invalid indices still
    /// take priority, and the same rows can be retried after clearing.
    #[test]
    fn stopped_attributes_are_not_display_coordinates() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering::Relaxed},
        };
        let signal = Arc::new(AtomicBool::new(true));
        for attribute in [GpuVertexAttribute::Position, GpuVertexAttribute::Normal] {
            let mut rows = [
                exact_vertex([0, 0, 0], [0, 0, 1]),
                exact_vertex([1, 0, 0], [0, 0, 1]),
                exact_vertex([0, 1, 0], [0, 0, 1]),
            ];
            let lane = match attribute {
                GpuVertexAttribute::Position => &mut rows[1].0[2],
                GpuVertexAttribute::Normal => &mut rows[1].1[2],
            };
            *lane = Real::from(9).sin();
            lane.abort(signal.clone());
            let indices = [0, 1, 2];
            signal.store(true, Relaxed);
            let expected = GpuMeshError::AttributeProjectionCancelled {
                vertex: 1,
                attribute,
            };
            assert_eq!(
                approximate_gpu_mesh_f32(&rows, &indices).unwrap_err(),
                expected
            );
            assert_eq!(
                approximate_gpu_mesh_f64(&rows, &indices).unwrap_err(),
                expected
            );
            assert_eq!(
                approximate_interleaved_gpu_mesh_f32(&rows, &indices).unwrap_err(),
                expected
            );
            assert_eq!(
                approximate_interleaved_gpu_mesh_f64(&rows, &indices).unwrap_err(),
                expected
            );
            assert_eq!(
                approximate_gpu_mesh_f64(&rows, &[0, 1, 3]).unwrap_err(),
                GpuMeshError::IndexOutOfBounds {
                    index_offset: 2,
                    index: 3,
                    vertex_count: 3
                }
            );
            signal.store(false, Relaxed);
            let split = approximate_gpu_mesh_f64(&rows, &indices).unwrap();
            let joined = approximate_interleaved_gpu_mesh_f32(&rows, &indices).unwrap();
            let (wide, narrow) = match attribute {
                GpuVertexAttribute::Position => (split.positions[1][2], joined.vertices[1].0[2]),
                GpuVertexAttribute::Normal => (split.normals[1][2], joined.vertices[1].1[2]),
            };
            assert_eq!(wide, 0.412_118_485_241_756_6);
            assert_eq!(narrow, 0.412_118_5);
        }
    }

    /// The conversion itself can observe a stop. Reject both a returned
    /// finite placeholder and absence before starting the second lane.
    #[test]
    fn projection_rechecks_the_signal_after_each_lane() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering::Relaxed},
        };
        let signal = Arc::new(AtomicBool::new(false));
        let mut row = [1, 2, 3].map(Real::from);
        row[0].abort(signal.clone());
        for result in [Some(0.), None] {
            signal.store(false, Relaxed);
            let attribute = GpuVertexAttribute::Position;
            let projected = try_approximate_row(
                &row,
                |v| {
                    assert!(std::ptr::eq(v, &row[0]));
                    signal.store(true, Relaxed);
                    result
                },
                7,
                attribute,
            );
            assert_eq!(
                projected,
                Err(GpuMeshError::AttributeProjectionCancelled {
                    vertex: 7,
                    attribute
                })
            );
        }
    }

    /// An infallible iterator promising more corners than the entire u32
    /// index space must fail before evaluating even its first triangle.
    #[test]
    fn guaranteed_triangle_count_checks_index_space_before_iteration() {
        let count = u32::MAX as usize / 3 + 1;
        let stream = (0..count).map(|_| panic!("unrepresentable stream was consumed"));
        assert_eq!(
            ExactGpuMeshBuffers::from_triangles_with_capacity(0, stream),
            Err(GpuMeshError::VertexCountExceededU32)
        );
    }

    /// On 32-bit targets an exact row table can exceed the inline byte limit
    /// while its sequential indices still fit. Check the native capacity cause.
    #[cfg(target_pointer_width = "32")]
    #[test]
    fn exact_gpu_byte_capacity_is_distinct_from_index_capacity() {
        let count = isize::MAX as usize / std::mem::size_of::<ExactGpuVertex>() / 3 + 1;
        let stream = (0..count).map(|_| panic!("unaddressable stream was consumed"));
        assert_eq!(
            ExactGpuMeshBuffers::from_triangles(stream),
            Err(GpuMeshError::BufferStorage(
                HypermeshError::CapacityOverflow {
                    operation: "exact GPU vertices"
                }
            ))
        );
    }

    /// A loose iterator upper bound can exceed every addressable buffer even
    /// when exactly one triangle is yielded. Its three corners still fit.
    #[test]
    fn loose_upper_bound_does_not_determine_output_size() {
        let triangle = std::array::from_fn(|_| exact_vertex([1, 2, 3], [0, 0, 1]));
        let rows = (0..usize::MAX)
            .take_while(|i| *i < 1)
            .map(|_| triangle.clone());
        assert_eq!(rows.size_hint(), (0, Some(usize::MAX)));
        let result = ExactGpuMeshBuffers::from_triangles(rows).unwrap();
        assert_eq!(result.vertices, triangle);
        assert_eq!(result.indices, [0, 1, 2]);
    }

    /// An oversized advisory capacity on an empty stream still yields empty buffers.
    #[test]
    fn empty_gpu_rows_accept_an_oversized_capacity_hint() {
        assert_eq!(
            ExactGpuMeshBuffers::from_triangles_with_capacity(usize::MAX, []).unwrap(),
            ExactGpuMeshBuffers::default(),
        );
    }

    /// Compare every position, normal and index in the two precisions and layouts.
    #[test]
    fn exact_triangle_rows_approximate_to_gpu_buffers() {
        let exact = ExactGpuMeshBuffers::from_triangles([[
            exact_vertex([0, 0, 0], [0, 0, 1]),
            exact_vertex([2, 0, 0], [0, 0, 1]),
            exact_vertex([0, 2, 0], [0, 0, 1]),
        ]])
        .unwrap();

        let gpu = exact.try_approximate_f32().unwrap();
        let gpu_f64 = exact.try_approximate_f64().unwrap();
        assert_eq!(
            gpu.positions,
            [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]]
        );
        assert_eq!(gpu.normals, [[0.0, 0.0, 1.0]; 3]);
        assert_eq!(gpu.indices, [0, 1, 2]);
        assert_eq!(
            gpu_f64.positions,
            [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]]
        );
        assert_eq!(gpu_f64.normals, [[0.0, 0.0, 1.0]; 3]);
        assert_eq!(gpu_f64.indices, gpu.indices);

        let interleaved_f32 =
            approximate_interleaved_gpu_mesh_f32(&exact.vertices, &exact.indices).unwrap();
        let interleaved_f64 =
            approximate_interleaved_gpu_mesh_f64(&exact.vertices, &exact.indices).unwrap();
        assert_eq!(
            interleaved_f32.vertices,
            gpu.positions
                .into_iter()
                .zip(gpu.normals)
                .collect::<Vec<_>>()
        );
        assert_eq!(interleaved_f32.indices, gpu.indices);
        assert_eq!(
            interleaved_f64.vertices,
            gpu_f64
                .positions
                .into_iter()
                .zip(gpu_f64.normals)
                .collect::<Vec<_>>()
        );
        assert_eq!(interleaved_f64.indices, gpu_f64.indices);
    }

    /// Report the offending offset and vertex count for split and interleaved binary32.
    #[test]
    fn approximation_rejects_an_invalid_index() {
        let vertices = [exact_vertex([0, 0, 0], [0, 0, 1])];
        assert_eq!(
            approximate_gpu_mesh_f32(&vertices, &[0, 0, 1]),
            Err(GpuMeshError::IndexOutOfBounds {
                index_offset: 2,
                index: 1,
                vertex_count: 1,
            })
        );
        assert_eq!(
            approximate_interleaved_gpu_mesh_f32(&vertices, &[0, 0, 1]),
            Err(GpuMeshError::IndexOutOfBounds {
                index_offset: 2,
                index: 1,
                vertex_count: 1,
            })
        );
    }

    /// A nonempty index stream whose length is one cannot represent whole triangles.
    #[test]
    fn approximation_rejects_an_incomplete_triangle_list() {
        let vertices = [exact_vertex([0, 0, 0], [0, 0, 1])];
        assert_eq!(
            approximate_gpu_mesh_f32(&vertices, &[0]),
            Err(GpuMeshError::IndexCountNotTriangleList { index_count: 1 })
        );
    }

    /// Cross the finite range of binary32 and then binary64 and check attribute error order.
    #[test]
    fn approximation_failure_is_explicit_at_each_precision() {
        let mut huge = Real::from(2);
        for _ in 0..8 {
            huge = huge.clone() * huge;
        }
        let vertices = [
            (
                [huge.clone(), 1.into(), 2.into()],
                [0.into(), 0.into(), 1.into()],
            ),
            ([0.into(), 0.into(), 0.into()], [huge, 1.into(), 0.into()]),
            exact_vertex([0, 0, 0], [0, 0, 1]),
        ];
        let indices = [0, 1, 2];

        assert_eq!(
            approximate_gpu_mesh_f32(&vertices, &indices),
            Err(GpuMeshError::AttributeApproximationFailed {
                vertex: 0,
                attribute: GpuVertexAttribute::Position,
            })
        );
        let binary64 = approximate_gpu_mesh_f64(&vertices, &indices).unwrap();
        assert!(binary64.positions[0][0] > f64::from(f32::MAX));
        assert_eq!(binary64.positions[0][1..], [1.0, 2.0]);
        assert_eq!(binary64.normals[1][1..], [1.0, 0.0]);

        let mut binary64_overflow = vertices.clone();
        let mut too_huge = binary64_overflow[0].0[0].clone();
        too_huge = too_huge.clone() * too_huge;
        too_huge = too_huge.clone() * too_huge;
        binary64_overflow[0].0[0] = too_huge;
        assert_eq!(
            approximate_gpu_mesh_f64(&binary64_overflow, &indices),
            Err(GpuMeshError::AttributeApproximationFailed {
                vertex: 0,
                attribute: GpuVertexAttribute::Position,
            })
        );
    }

    /// Report the first missing corner of a Boolean result before constructing its normal.
    #[test]
    fn boolean_mesh_rejects_an_invalid_source_index() {
        let vertices = vec![Point3::origin()];
        let result = BooleanMeshResult {
            triangles: vec![[0, 4, 0]],
            sources: Vec::new(),
            exterior_inside: false,
        };

        assert_eq!(
            result.to_exact_gpu_mesh_buffers(&vertices),
            Err(GpuMeshError::SourceTriangleIndexOutOfBounds {
                triangle: 0,
                corner: 1,
                index: 4,
                vertex_count: 1,
            })
        );
    }

    /// Build a flat normal for trigonometric vertices and check its projected squared length.
    #[test]
    fn exact_gpu_exports_certify_computable_triangle_normals() {
        // Trigonometric coordinates carry no structural nonzero facts, so the
        // normal's length is certified by exact refinement.
        let angle = Real::pi() / Real::from(16);
        let angle = angle.unwrap();
        let positions = vec![
            Point3::origin(),
            Point3::new(angle.clone().cos(), angle.clone().sin(), Real::zero()),
            Point3::new(Real::zero(), angle.clone().cos(), angle.sin()),
        ];
        let mesh = TriangleMesh::new(positions, vec![Triangle::new(0, 1, 2)]);

        let gpu = mesh.try_to_gpu_mesh_f64().unwrap();
        let [x, y, z] = gpu.normals[0];
        assert!((x * x + y * y + z * z - 1.0).abs() < 1e-12);
        assert_eq!(gpu.indices, [0, 1, 2]);
    }

    /// Distinguish the proved trigonometric zero from a strictly unresolved identity
    /// through native and Boolean-row entry points.
    #[test]
    fn exact_gpu_exports_keep_undecided_normals_distinct_from_degeneracy() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        // sin(a)^2 + cos(a)^2 = 1 is a retained scalar relation, so this
        // height is a proved zero and the triangle is certified degenerate.
        let pythagorean = &sine * &sine + &cosine * &cosine - Real::one();
        let flat = TriangleMesh::new(
            vec![
                Point3::origin(),
                Point3::new(1.into(), 0.into(), 0.into()),
                Point3::new(0.into(), pythagorean, 0.into()),
            ],
            vec![Triangle::new(0, 1, 2)],
        );
        assert_eq!(
            flat.to_exact_gpu_mesh_buffers(),
            Err(GpuMeshError::TriangleNormalUnavailable { triangle: 0 })
        );
        // No retained relation proves the angle-addition zero.
        let zero = (Real::e() + Real::one()).sin()
            - &sine * Real::one().cos()
            - &cosine * Real::one().sin();
        let positions = vec![
            Point3::origin(),
            Point3::new(1.into(), 0.into(), 0.into()),
            Point3::new(0.into(), zero, 0.into()),
        ];
        let mesh = TriangleMesh::new(positions.clone(), vec![Triangle::new(0, 1, 2)]);
        let result = BooleanMeshResult {
            triangles: vec![[0, 1, 2]],
            sources: Vec::new(),
            exterior_inside: false,
        };
        for error in [
            mesh.to_exact_gpu_mesh_buffers().unwrap_err(),
            result.to_exact_gpu_mesh_buffers(&positions).unwrap_err(),
        ] {
            assert_eq!(error, GpuMeshError::TriangleNormalUndecided { triangle: 0 });
        }
    }

    /// Collinear exact vertices have no unit normal in either triangle carrier.
    #[test]
    fn exact_gpu_exports_reject_degenerate_triangle_normals() {
        let positions = vec![
            Point3::origin(),
            Point3::new(Real::one(), Real::zero(), Real::zero()),
            Point3::new(Real::from(2), Real::zero(), Real::zero()),
        ];
        let mesh = TriangleMesh::new(positions.clone(), vec![Triangle::new(0, 1, 2)]);
        assert_eq!(
            mesh.to_exact_gpu_mesh_buffers(),
            Err(GpuMeshError::TriangleNormalUnavailable { triangle: 0 })
        );

        let result = BooleanMeshResult {
            triangles: vec![[0, 1, 2]],
            sources: Vec::new(),
            exterior_inside: false,
        };
        assert_eq!(
            result.to_exact_gpu_mesh_buffers(&positions),
            Err(GpuMeshError::TriangleNormalUnavailable { triangle: 0 })
        );
    }

    /// Check exact index order and projected positive-z normals on one oriented face.
    #[test]
    fn boolean_mesh_exports_flat_shaded_gpu_rows() {
        let vertices = vec![
            Point3::origin(),
            Point3::new(Real::from(2), Real::zero(), Real::zero()),
            Point3::new(Real::zero(), Real::from(2), Real::zero()),
        ];
        let result = BooleanMeshResult {
            triangles: vec![[0, 1, 2]],
            sources: Vec::new(),
            exterior_inside: false,
        };

        let gpu = result.try_to_gpu_mesh_f32(&vertices).unwrap();
        let gpu_f64 = result.try_to_gpu_mesh_f64(&vertices).unwrap();
        assert_eq!(
            gpu.positions,
            [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]]
        );
        assert_eq!(gpu.normals, [[0.0, 0.0, 1.0]; 3]);
        assert_eq!(gpu.indices, [0, 1, 2]);
        assert_eq!(
            gpu_f64.positions,
            [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]]
        );
        assert_eq!(gpu_f64.normals, [[0.0, 0.0, 1.0]; 3]);
        assert_eq!(gpu_f64.indices, gpu.indices);
    }
}
