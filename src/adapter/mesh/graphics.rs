//! Flat graphics output. Source keys retain both native owners. Cached
//! projections are immutable for the duration of any shared borrow.

use super::{AdapterResult, F32, F64, I128, MeshVertex, RawReal, ScalarAdapter, map_rows};
use crate::{adapter::scalar::real3_to_scalar, errors::ValidationError};
use hyperlattice::{Point3, Real};
use hypermesh::{MeshRows, Triangle, TriangleMesh};
use std::{
    any::{Any, TypeId},
    cell::RefCell,
    sync::Arc,
};
use triomphe::Arc as Shared;

/// Flat-shaded display rows in the selected host scalar format.
///
/// The two owners adopt the converted vertex and native index tables.
/// Cloning shares both. Borrow slices for upload. To edit a returned
/// table, use [`triomphe::Arc::make_mut`]. Detaching shared data may
/// allocate and clone every row of that table without a recovery path.
///
/// Positions and normals may be rounded. These rows carry no source
/// fidelity or topology certificate. Keep the native mesh for decisions.
#[derive(Clone, Debug, PartialEq)]
pub struct GraphicsMesh<S> {
    /// One position and flat normal per triangle corner in source order.
    pub vertices: Shared<MeshRows<MeshVertex<S>>>,
    /// Flat triangle index stream addressing `vertices`.
    pub indices: Shared<MeshRows<u32>>,
}

/// Transfer a full vector and check the single shared header allocation.
/// On refusal the supplied table and all its components are dropped.
fn share<T>(rows: Vec<T>) -> AdapterResult<Shared<MeshRows<T>>> {
    Shared::try_new(MeshRows::from(rows.into_boxed_slice()))
        .map_err(|_| ValidationError::AllocationFailed { elements: 1 }.into())
}

/// Store the four built-in projections inline without a type-erased box.
/// Their host types are distinct. A custom adapter can use the same host
/// type while rejecting different values or returning mutable components.
enum Projection {
    /// Native scalar clones, preserving the coordinate definitions.
    Real(
        /// Native positions and normals, shared without projection.
        GraphicsMesh<Real>,
    ),
    /// Lossy binary32 rows.
    F32(
        /// Single-precision rows for the built-in binary32 adapter.
        GraphicsMesh<f32>,
    ),
    /// Lossy binary64 rows.
    F64(
        /// Double-precision rows for the built-in binary64 adapter.
        GraphicsMesh<f64>,
    ),
    /// Recognized integer rows.
    I128(
        /// Exact integer components within the signed host range.
        GraphicsMesh<i128>,
    ),
}

impl Projection {
    /// Clone shared owners only for a known built-in conversion strategy.
    fn capture<A: ScalarAdapter>(graphics: &GraphicsMesh<A::Scalar>) -> Option<Self> {
        let rows = graphics as &dyn Any;
        let adapter = TypeId::of::<A>();
        if adapter == TypeId::of::<RawReal>() {
            rows.downcast_ref().cloned().map(Self::Real)
        } else if adapter == TypeId::of::<F32>() {
            rows.downcast_ref().cloned().map(Self::F32)
        } else if adapter == TypeId::of::<F64>() {
            rows.downcast_ref().cloned().map(Self::F64)
        } else if adapter == TypeId::of::<I128>() {
            rows.downcast_ref().cloned().map(Self::I128)
        } else {
            None
        }
    }

    /// The variant identifies the built-in adapter. Check the strategy
    /// before recovering its scalar type, even for another f64 adapter.
    #[inline]
    fn get<A: ScalarAdapter>(&self) -> Option<GraphicsMesh<A::Scalar>> {
        let adapter = TypeId::of::<A>();
        let rows: &dyn Any = match self {
            Self::Real(rows) if adapter == TypeId::of::<RawReal>() => rows,
            Self::F32(rows) if adapter == TypeId::of::<F32>() => rows,
            Self::F64(rows) if adapter == TypeId::of::<F64>() => rows,
            Self::I128(rows) if adapter == TypeId::of::<I128>() => rows,
            _ => return None,
        };
        rows.downcast_ref().cloned()
    }
}

/// Retain both source owners so their addresses cannot be recycled.
struct Entry {
    /// Position identity, invalidated by copy-on-write edits.
    positions: Arc<MeshRows<Point3>>,
    /// Triangle identity, independent of the position owner.
    triangles: Arc<MeshRows<Triangle>>,
    /// Fully converted rows. Failures are never inserted.
    projection: Projection,
}

/// Per-thread FIFO. The entry count does not bound the retained bytes.
struct Cache {
    /// Most recent insertion first. Empty slots follow occupied ones.
    entries: [Option<Entry>; 8],
}

thread_local! {
    /// Inline slots require no allocator call during lookup or eviction.
    static CACHE: RefCell<Cache> = const {
        RefCell::new(Cache { entries: [const { None }; 8] })
    };
}

/// Reuse stable built-in projections. Conversions and user code run outside
/// cache borrows. Never retain a source with an attached stop signal, even
/// when the flag is currently clear. A hit then needs no signal scan.
#[inline]
pub(super) fn export<A: ScalarAdapter>(
    source: &TriangleMesh,
) -> AdapterResult<GraphicsMesh<A::Scalar>> {
    let hit = CACHE.with_borrow(|cache| {
        for slot in &cache.entries {
            let entry = slot.as_ref()?;
            if Arc::ptr_eq(&entry.positions, &source.positions)
                && Arc::ptr_eq(&entry.triangles, &source.triangles)
                && let Some(rows) = entry.projection.get::<A>()
            {
                return Some(rows);
            }
        }
        None
    });
    match hit {
        Some(rows) => Ok(rows),
        None => build::<A>(source),
    }
}

/// Allocate and convert only on a miss. Publish the cache entry after
/// both tables and their independent shared owners have succeeded.
#[inline(never)]
fn build<A: ScalarAdapter>(source: &TriangleMesh) -> AdapterResult<GraphicsMesh<A::Scalar>> {
    let mesh = source.to_exact_gpu_mesh_buffers()?;
    let vertices = map_rows(&mesh.vertices, |(position, normal)| {
        Ok((real3_to_scalar::<A>(position)?, real3_to_scalar::<A>(normal)?))
    })?;
    let graphics = GraphicsMesh {
        vertices: share(vertices)?,
        indices: share(mesh.indices)?,
    };
    if let Some(projection) = Projection::capture::<A>(&graphics)
        && !source.positions.iter().any(|p| {
            p.x.abort_signal().is_some()
                || p.y.abort_signal().is_some()
                || p.z.abort_signal().is_some()
        })
    {
        CACHE.with_borrow_mut(|cache| {
            cache.entries.rotate_right(1);
            cache.entries[0] = Some(Entry {
                positions: source.positions.clone(),
                triangles: source.triangles.clone(),
                projection,
            });
        });
    }
    Ok(graphics)
}
