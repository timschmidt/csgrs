//! Checked conversion between indexed native geometry and JavaScript display buffers.
//!
//! Import starts a new model with untracked history. Projection preserves row
//! order and winding, with no test for collapse after rounding. Table reservations
//! exclude scalar storage, shared mesh owners and the JS engine's own copies.

use super::{geometry_count, invalid_input, property, real_to_js};
use crate::errors::ValidationError;
use crate::hyper_math::hreal_from_f64;
use crate::solid;
use hyperlattice::Point3;
use hypermesh::{Triangle, TriangleMesh};
use js_sys::{Float64Array, Function, Object, Reflect, Symbol, Uint32Array};
use wasm_bindgen::prelude::*;

/// Owned, mutable snapshots. Only a region export carries triangulation certainty.
#[wasm_bindgen(typescript_custom_section)]
const DISPLAY_TYPES: &str = r#"
/** XYZ display triples and zero-based triangle indices. No source history. */
export interface MeshDisplayArrays {
    positions: Float64Array;
    normals: Float64Array;
    indices: Uint32Array;
}
/** The receipt covers native triangulation before binary64 display. */
export interface RegionDisplayArrays extends MeshDisplayArrays {
    certainty: GeometryCertaintyJs;
    approximate512Consumed: boolean;
}
"#;

/// Call the built-in typed array accessor directly on the supplied view.
/// This works across realms and ignores shadowing own properties. An
/// incompatible receiver cannot manufacture typed storage by setting a tag.
fn accessor(prototype: &Object, view: &JsValue, key: &JsValue) -> Result<JsValue, JsValue> {
    let descriptor = Object::get_own_property_descriptor(prototype, key);
    Reflect::get(&descriptor, &"get".into())?
        .dyn_into::<Function>()?
        .call0(view)
}

/// Require a live typed view of the declared kind, even for zero rows.
/// The length getter alone maps a detached or out-of-bounds view to zero.
/// Creating its intrinsic values iterator validates the view without
/// reading or converting any element. No iterator is advanced.
fn view_length(prototype: &Object, view: &JsValue, kind: &str) -> Result<usize, JsValue> {
    let invalid = || invalid_input(&format!("expected a live {kind}"));
    let tag = accessor(prototype, view, &Symbol::to_string_tag()).map_err(|_| invalid())?;
    if tag != kind {
        return Err(invalid());
    }
    Reflect::get(prototype, &"values".into())
        .and_then(JsCast::dyn_into::<Function>)
        .and_then(|values| values.call0(view))
        .map_err(|_| invalid())?;
    let length = accessor(prototype, view, &"length".into())
        .ok()
        .and_then(|n| n.as_f64())
        .ok_or_else(invalid)?;
    geometry_count(length, kind)
}

/// Borrow genuine typed arrays instead of asking the glue to coerce and
/// copy arbitrary array-like values. The caller must keep the buffers
/// stable throughout the synchronous read, including across workers.
pub(super) fn import(
    positions: &Float64Array,
    indices: &Uint32Array,
) -> Result<TriangleMesh, JsValue> {
    let prototype =
        Object::get_prototype_of(&Object::get_prototype_of(&Uint32Array::new_with_length(0)));
    let coordinates = view_length(&prototype, positions, "Float64Array")?;
    let corners = view_length(&prototype, indices, "Uint32Array")?;
    if !coordinates.is_multiple_of(3) || !corners.is_multiple_of(3) {
        return Err(invalid_input(
            "positions and indices must contain complete triples",
        ));
    }
    mesh_from_rows(
        coordinates / 3,
        corners / 3,
        |i| positions.get_index(i),
        |i| indices.get_index(i),
    )
    .map_err(super::geometry_error)
}

/// Reserve both row tables before any read. Counts are complete triples
/// from views of at most u32::MAX elements. Promote every coordinate, even
/// unused ones, and reject the first invalid index. Geometry stays local
/// until the mesh takes both exact-capacity buffers. Shared headers and
/// construction facts still allocate separately.
fn mesh_from_rows(
    vertices: usize,
    faces: usize,
    coordinate: impl Fn(u32) -> f64,
    index: impl Fn(u32) -> u32,
) -> Result<TriangleMesh, ValidationError> {
    let mut positions = solid::reserved(vertices)?;
    let mut triangles = solid::reserved(faces)?;
    for row in 0..vertices {
        let offset = (3 * row) as u32;
        let axis = |i| hreal_from_f64(coordinate(i)).map_err(ValidationError::InvalidNumber);
        positions.push(Point3::new(
            axis(offset)?,
            axis(offset + 1)?,
            axis(offset + 2)?,
        ));
    }
    for row in 0..faces {
        let offset = (3 * row) as u32;
        let vertex = |i| {
            let index = index(i) as usize;
            if index >= vertices {
                return Err(ValidationError::IndexOutOfRangeWithLen {
                    index,
                    len: vertices,
                });
            }
            Ok(index)
        };
        triangles.push(Triangle::new(
            vertex(offset)?,
            vertex(offset + 1)?,
            vertex(offset + 2)?,
        ));
    }
    Ok(TriangleMesh::new(positions, triangles))
}

/// Reserve a flat table without truncating a JS element count or a native
/// byte length. Overflow and allocation refusal have distinct diagnostics.
fn triples<T>(rows: usize) -> Result<Vec<T>, ValidationError> {
    let len = rows
        .checked_mul(3)
        .filter(|&len| u32::try_from(len).is_ok())
        .ok_or(ValidationError::CapacityOverflow)?;
    solid::reserved(len)
}

/// Project all XYZ rows, retaining unused vertices and the NaN marker
/// for a coordinate without a finite binary64 view.
pub(super) fn positions(mesh: &TriangleMesh) -> Result<Vec<f64>, ValidationError> {
    let mut result = triples(mesh.positions.len())?;
    for p in mesh.positions.iter() {
        result.extend([&p.x, &p.y, &p.z].map(real_to_js));
    }
    Ok(result)
}

/// Copy triangle order and winding. Even a mesh wrapped directly by Rust
/// must reference existing positions and fit the JS unsigned index type.
pub(super) fn indices(mesh: &TriangleMesh) -> Result<Vec<u32>, ValidationError> {
    let mut result = triples(mesh.triangles.len())?;
    for triangle in mesh.triangles.iter() {
        for index in triangle.indices() {
            if index >= mesh.positions.len() {
                return Err(ValidationError::IndexOutOfRangeWithLen {
                    index,
                    len: mesh.positions.len(),
                });
            }
            result.push(u32::try_from(index).map_err(|_| ValidationError::CapacityOverflow)?);
        }
    }
    Ok(result)
}

/// Sum projected unit face normals at each incident vertex, then normalize
/// in binary64. A proved zero cross product contributes no direction.
/// Unused vertices and sums that cancel in binary64 stay zero. Rescale
/// tiny surviving sums before normalization. This cannot recover bits
/// already lost in projection or addition. An undecided native length or
/// other scalar failure blocks the buffer. Resolve indices before use.
pub(super) fn normals(mesh: &TriangleMesh) -> Result<Vec<f64>, ValidationError> {
    let mut result = triples::<f64>(mesh.positions.len())?;
    result.resize(3 * mesh.positions.len(), 0.0);
    for &triangle in mesh.triangles.iter() {
        let [a, b, c] = mesh.triangle_points(triangle)?;
        let unit = match (b - a).unit_cross_checked(&(c - a)) {
            Ok(unit) => unit,
            Err(hyperreal::Problem::DivideByZero) => continue,
            Err(error) => return Err(error.into()),
        };
        let components = unit.0.each_ref().map(real_to_js);
        for index in triangle.indices() {
            for (axis, component) in components.into_iter().enumerate() {
                result[3 * index + axis] += component;
            }
        }
    }
    let squared_length = |[x, y, z]: [f64; 3]| x * x + y * y + z * z;
    for normal in result.as_chunks_mut::<3>().0 {
        let mut squared = squared_length(*normal);
        if squared < f64::MIN_POSITIVE {
            // Squaring can erase even a normal (non-subnormal) component.
            // Divide directly so a subnormal scale needs no reciprocal.
            let scale = normal[0].abs().max(normal[1].abs()).max(normal[2].abs());
            if scale == 0.0 {
                continue;
            }
            normal.iter_mut().for_each(|v| *v /= scale);
            squared = squared_length(*normal);
        }
        let length = squared.sqrt();
        if length > 0.0 {
            normal.iter_mut().for_each(|component| *component /= length);
        }
    }
    Ok(result)
}

/// Build the constant positive Z normals for a triangulated planar region.
/// This requires no face predicates or per-vertex normalization.
pub(super) fn planar_normals(mesh: &TriangleMesh) -> Result<Vec<f64>, ValidationError> {
    let mut result = triples(mesh.positions.len())?;
    for _ in mesh.positions.iter() {
        result.extend([0.0, 0.0, 1.0]);
    }
    Ok(result)
}

/// Publish three independent JS arrays only after all native conversions
/// succeed. The caller chooses the spatial or planar normal convention.
pub(super) fn display(
    mesh: &TriangleMesh,
    normal_rows: fn(&TriangleMesh) -> Result<Vec<f64>, ValidationError>,
) -> Result<Object, ValidationError> {
    let positions = positions(mesh)?;
    let indices = indices(mesh)?;
    let normals = normal_rows(mesh)?;
    let object = Object::new();
    property(
        &object,
        "positions",
        &Float64Array::from(positions.as_slice()),
    );
    property(&object, "normals", &Float64Array::from(normals.as_slice()));
    property(&object, "indices", &Uint32Array::from(indices.as_slice()));
    Ok(object)
}

#[cfg(test)]
mod tests {
    //! Exercise validation before JS publication without invoking host imports.
    use super::*;
    use hyperreal::Real;

    /// Two faces sharing X with unequal areas. Y and Z each contribute one
    /// unit direction to the shared edge. The unused fifth vertex stays zero.
    fn wedge() -> TriangleMesh {
        let data = [0., 0., 0., 2., 0., 0., 0., 1., 0., 0., 0., 4., 0.25, 0., 0.];
        let corners = [0, 1, 2, 1, 0, 3];
        mesh_from_rows(5, 2, |i| data[i as usize], |i| corners[i as usize]).unwrap()
    }

    /// Flat JS table sizes must fit both address arithmetic and the unsigned
    /// element count. Empty tables require no allocation or row reads.
    #[test]
    fn triple_capacity_is_checked_before_allocation() {
        for count in [usize::MAX, u32::MAX as usize / 3 + 1] {
            assert!(matches!(
                triples::<f64>(count),
                Err(ValidationError::CapacityOverflow)
            ));
        }
        let empty = mesh_from_rows(0, 0, |_| unreachable!(), |_| unreachable!()).unwrap();
        assert!(positions(&empty).unwrap().is_empty());
        assert!(normals(&empty).unwrap().is_empty());
        assert!(indices(&empty).unwrap().is_empty());
    }

    /// Out-of-range native corners never panic or truncate during display.
    /// A separate position request has no dependency on triangle validity.
    #[test]
    fn raw_mesh_indices_are_checked_before_normal_access() {
        let mut mesh = wedge();
        mesh.triangles = hypermesh::MeshRows::share([Triangle::new(0, 1, usize::MAX)]);
        assert_eq!(positions(&mesh).unwrap().len(), 15);
        assert!(matches!(
            indices(&mesh),
            Err(ValidationError::IndexOutOfRangeWithLen {
                index: usize::MAX,
                len: 5
            })
        ));
        assert!(matches!(
            normals(&mesh),
            Err(ValidationError::Mesh(
                hypermesh::HypermeshError::VertexIndexOutOfBounds {
                    index: usize::MAX,
                    vertex_count: 5
                }
            ))
        ));
    }

    /// Two faces share the directed X edge. Their unit Z components
    /// cancel exactly, so any surviving tilt must give a unit Y direction
    /// at both endpoints, even when its square underflows in binary64.
    #[test]
    fn nearly_opposing_faces_keep_the_projected_direction() {
        for tilt in [
            0.0,
            2.0_f64.powi(-600),
            -3.0 * 2.0_f64.powi(-540),
            f64::from_bits(1),
        ] {
            let rows = [0., 0., 0., 1., 0., 0., 0., 1., -tilt, 0., -1., -tilt];
            let corners = [0, 1, 2, 0, 1, 3];
            let mesh =
                mesh_from_rows(4, 2, |i| rows[i as usize], |i| corners[i as usize]).unwrap();
            let expected = if tilt == 0.0 { 0.0 } else { tilt.signum() };
            let result = normals(&mesh).unwrap();
            assert_eq!(&result[..6], &[0., expected, 0., 0., expected, 0.]);
            assert_eq!(&result[6..], &[0., tilt, 1., 0., tilt, -1.]);
            assert_eq!(positions(&mesh).unwrap(), rows);
        }
    }

    /// The incident directions are proportional to (3t,4t,±1). Their
    /// binary64 sum has two subnormal components in the ratio 3 to 4.
    #[test]
    fn subnormal_normalization_preserves_component_ratio() {
        let t = f64::from_bits(1);
        let rows = [
            0.,
            0.,
            0.,
            1.,
            0.,
            -3. * t,
            0.,
            1.,
            -4. * t,
            0.,
            1.,
            4. * t,
            1.,
            0.,
            3. * t,
        ];
        let corners = [0, 1, 2, 0, 3, 4];
        let mesh =
            mesh_from_rows(5, 2, |i| rows[i as usize], |i| corners[i as usize]).unwrap();
        assert_eq!(&normals(&mesh).unwrap()[..3], &[0.6, 0.8, 0.]);
    }

    /// Pin the two native direction decisions and the exact row order before
    /// checking equal weighting, the unused vertex and the planar convention.
    #[test]
    fn projected_channels_preserve_order_and_weight_unit_faces() {
        let mesh = wedge();
        assert_eq!(&mesh.positions[4].x * &Real::from(4), Real::one());
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::reset();
        let compute = || {
            assert_eq!(indices(&mesh).unwrap(), [0, 1, 2, 1, 0, 3]);
            assert_eq!(
                positions(&mesh).unwrap(),
                [0., 0., 0., 2., 0., 0., 0., 1., 0., 0., 0., 4., 0.25, 0., 0.]
            );
            assert_eq!(planar_normals(&mesh).unwrap(), [0., 0., 1.].repeat(5));
            normals(&mesh).unwrap()
        };
        #[cfg(feature = "dispatch-trace")]
        let result = {
            use hyperreal::dispatch_trace;
            let result = dispatch_trace::with_recording(compute);
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlattice_vector", "method", "unit-cross-checked"),
                2
            );
            result
        };
        #[cfg(not(feature = "dispatch-trace"))]
        let result = compute();
        let n = 1.0 / 2.0_f64.sqrt();
        assert_eq!(
            result,
            [0., n, n, 0., n, n, 0., 0., 1., 0., 1., 0., 0., 0., 0.]
        );
    }
}
