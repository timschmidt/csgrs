//! Primitive-scalar facade for the Hyperreal-backed CSGRS core.
//!
//! This module keeps primitive scalar types at the API boundary. Geometry stored
//! in the wrapped native mesh and curve values remains the raw `hyperreal::Real`
//! representation owned by `csgrs`, `hyperlattice`, `hypercurve`, and
//! `hypermesh`.

#[cfg(feature = "curve")]
pub mod curve;
pub mod mesh;
pub mod scalar;

#[cfg(feature = "curve")]
/// Accepts finite binary32 inputs exactly and can round exported region coordinates.
pub use curve::CurveRegionF32;
#[cfg(feature = "curve")]
/// Accepts finite binary64 inputs exactly and can round exported region coordinates.
pub use curve::CurveRegionF64;
#[cfg(feature = "curve")]
/// Accepts integer inputs and can fail to express a region coordinate as an integer.
pub use curve::CurveRegionI128;
#[cfg(feature = "curve")]
/// Keeps native real coordinates on both sides of the region adapter.
pub use curve::RawCurveRegion;
#[cfg(feature = "curve")]
/// Selects host scalar conversions while retaining the native filled region.
pub use curve::ScalarCurve;
/// Provides the native coordinate type shared by the mesh and region adapters.
///
pub use hyperreal::Real;
/// Shares flat-shaded display data without carrying source fidelity guarantees.
pub use mesh::GraphicsMesh;
/// Pairs exported host positions with triangle indices, omitting normals and receipts.
pub use mesh::IndexedMeshBuffers;
/// Pairs one display position with its flat-shading normal.
pub use mesh::MeshVertex;
/// Keeps native real coordinates on both sides of the mesh adapter.
pub use mesh::RawTriangleMesh;
/// Selects host scalar conversions while retaining the native triangle mesh.
pub use mesh::ScalarMesh;
/// Accepts exact finite binary32 values and permits rounding on mesh export.
pub use mesh::TriangleMeshF32;
/// Accepts exact finite binary64 values and permits rounding on mesh export.
pub use mesh::TriangleMeshF64;
/// Accepts integer inputs and requires representable integers on coordinate export.
pub use mesh::TriangleMeshI128;
/// Distinguishes scalar conversion failures from geometry and graphics errors.
pub use scalar::AdapterError;
/// Propagates adapter failures across conversion and modeling steps.
pub use scalar::AdapterResult;
/// Imports finite `f32` values exactly and requests a lossy binary32 view on export.
pub use scalar::F32;
/// Imports finite `f64` values exactly, so `0.1_f64` differs from the ratio 1/10.
pub use scalar::F64;
/// Exports only recognized rational values that fit exactly in a signed 128-bit integer.
pub use scalar::I128;
/// Passes native reals through without projection, cloning on export.
pub use scalar::RawReal;
/// Defines how host values enter native geometry and how to convert results back.
pub use scalar::ScalarAdapter;

/// Axis-aligned bounds expressed in the adapter's host scalar type.
///
/// Native minimum and maximum coordinates are converted independently. With a
/// lossy float adapter these are rounded views, not certified outward bounds;
/// they need not enclose the original exact geometry. Public fields impose no
/// validation when callers construct this type directly.
#[derive(Clone, Debug, PartialEq)]
pub struct Aabb3<S> {
    /// Converted lower XYZ coordinates.
    pub mins: [S; 3],
    /// Converted upper XYZ coordinates.
    pub maxs: [S; 3],
}

/// Convert native extrema in minimum-then-maximum XYZ order.
///
/// Returns the first scalar export error. No outward rounding, topology proof,
/// or certainty receipt is added to the selected adapter's conversion contract.
fn convert_bounds<A: ScalarAdapter>(
    bounds: hyperlattice::Aabb,
) -> AdapterResult<Aabb3<A::Scalar>> {
    Ok(Aabb3 {
        mins: [
            A::from_real(&bounds.mins.x)?,
            A::from_real(&bounds.mins.y)?,
            A::from_real(&bounds.mins.z)?,
        ],
        maxs: [
            A::from_real(&bounds.maxs.x)?,
            A::from_real(&bounds.maxs.y)?,
            A::from_real(&bounds.maxs.z)?,
        ],
    })
}

/// Reserve the full adapter table before converting rows in source order.
/// A failed reservation or conversion drops any rows owned by this call.
fn map_rows<T, U>(
    rows: &[T],
    mut convert: impl FnMut(&T) -> AdapterResult<U>,
) -> AdapterResult<Vec<U>> {
    let mut output = crate::solid::reserved(rows.len())?;
    for row in rows {
        output.push(convert(row)?);
    }
    Ok(output)
}

/// Boundary regressions for primitive and exact scalar adapter strategies.
#[cfg(test)]
mod tests {
    #[cfg(feature = "curve")]
    use crate::adapter::ScalarCurve;
    use crate::adapter::{AdapterError, F32, F64, I128, RawReal, ScalarAdapter, ScalarMesh};
    use hyperreal::Real;

    /// Checks translated cube bounds through the binary64 facade.
    #[test]
    fn f64_mesh_adapter_converts_at_edges() {
        let cube = ScalarMesh::<F64>::cube(2.0).unwrap();
        let moved = cube.translate(1.0, 0.0, 0.0).unwrap();
        let bounds = moved.bounding_box().unwrap().unwrap();

        assert_eq!(bounds.mins, [1.0, 0.0, 0.0]);
        assert_eq!(bounds.maxs, [3.0, 2.0, 2.0]);
    }

    /// Checks rejection of a known fraction and exact export of an integer.
    #[test]
    fn i128_adapter_rejects_fractional_output() {
        let one_half = (Real::one() / Real::from(2_u8)).unwrap();
        assert!(I128::from_real(&one_half).is_err());
        assert_eq!(I128::from_real(&Real::from(12_i128)).unwrap(), 12);
    }

    /// Checks exact planar bounds through the native-real curve facade.
    #[test]
    #[cfg(feature = "curve")]
    fn raw_real_profile_stays_exact_at_boundary() {
        let width = Real::from(3_i128);
        let profile =
            ScalarCurve::<RawReal>::square(width.clone(), crate::GeometryContext::STRICT)
                .unwrap();
        let bounds = profile
            .and_then(|profile| profile.bounding_box(crate::GeometryContext::STRICT))
            .unwrap()
            .require_certified()
            .unwrap()
            .unwrap();

        assert_eq!(bounds.mins, [Real::zero(), Real::zero(), Real::zero()]);
        assert_eq!(bounds.maxs, [width.clone(), width.clone(), Real::zero()]);
    }

    /// Checks matching vertex counts and index topology for binary32/64 exports.
    #[test]
    fn primitive_graphics_adapters_match_core_gpu_buffers() {
        let raw = ScalarMesh::<RawReal>::cube(Real::from(2))
            .unwrap()
            .into_native();

        let actual_f32 = ScalarMesh::<F32>::from_native(raw.clone())
            .graphics_mesh()
            .unwrap();
        let actual_f64 = ScalarMesh::<F64>::from_native(raw).graphics_mesh().unwrap();
        assert_eq!(actual_f32.vertices.len(), actual_f64.vertices.len());
        assert_eq!(actual_f32.indices, actual_f64.indices);
    }

    /// Checks cube vertex counts and indices through native-real and integer exports.
    #[test]
    fn exact_and_integer_graphics_adapters_keep_generic_conversion() {
        let raw = ScalarMesh::<RawReal>::cube(Real::from(2))
            .unwrap()
            .into_native();
        let actual = ScalarMesh::<RawReal>::from_native(raw)
            .graphics_mesh()
            .unwrap();
        assert_eq!(actual.vertices.len(), 36);
        assert_eq!(&actual.indices[..], (0..36).collect::<Vec<_>>());

        let integer = ScalarMesh::<I128>::cube(2).unwrap().graphics_mesh().unwrap();
        assert_eq!(integer.vertices.len(), 36);
        assert_eq!(&integer.indices[..], (0..36).collect::<Vec<_>>());
    }

    /// Checks that an oversized exact cube fails binary32 graphics export.
    #[test]
    fn f32_graphics_adapter_preserves_strict_overflow_error() {
        let mut huge = Real::from(2);
        for _ in 0..8 {
            huge = huge.clone() * huge;
        }
        let raw = ScalarMesh::<RawReal>::cube(huge).unwrap().into_native();

        assert_eq!(
            ScalarMesh::<F32>::from_native(raw).graphics_mesh(),
            Err(AdapterError::NotFiniteApproximation)
        );
    }
}
