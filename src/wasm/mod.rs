//! WebAssembly bindings and JavaScript-facing conversion helpers.
//!
//! Native carriers retain exact scalar data. JavaScript numbers enter as their
//! exact finite binary64 values; numeric getters are lossy views and return NaN
//! when no finite view is available. For example, `0.1` is not the rational 1/10.
//! Context results expose decision certainty separately from construction history
//! and source fidelity. Modeling and input failures throw a host-owned
//! `GeometryError` with a stable category in `code` and diagnostic text in
//! `message`. Native payloads stay in Rust. Query statuses, interchange
//! errors and failures of the generated JavaScript glue have separate contracts.

use crate::hyper_math::{hreal_from_f64, hreal_to_f64};
use hyperlattice::{Point3, Real, Vector3};
use js_sys::{Float64Array, Object, Reflect, Uint32Array};
use wasm_bindgen::{JsCast, JsValue};

/// Query statuses, construction qualifications and explicit operation receipts.
pub mod context_js;
/// Native filled-region modeling and curve/mesh outcome bindings.
pub mod curve_js;
/// Host-owned JavaScript interchange diagnostics and TypeScript declarations.
mod io_error_js;
/// Exact matrix storage with row-major numeric ingress and display egress.
pub mod matrix_js;
/// Native triangle-mesh modeling, queries and finite interchange bindings.
pub mod mesh_js;
/// Native plane construction and reflection with optional explicit receipts.
pub mod plane_js;
/// Exact point storage exposed through finite numeric coordinate views.
pub mod point_js;
/// Native vector arithmetic, strict predicates and finite scalar views.
pub mod vector_js;

/// Defines an ordinary writable, enumerable, configurable field on a fresh JS object or Error.
/// With ordinary prototypes, checking for an absent key invokes no getters. Only then
/// can assignment create the field without calling an inherited setter. For existing
/// names, define the field directly with a descriptor that cannot inherit any keys.
fn property(target: &Object, name: &str, value: &JsValue) {
    let name = JsValue::from_str(name);
    if !Reflect::has(target, &name).expect("ordinary property lookup cannot throw")
        && Reflect::set(target, &name, value).expect("fresh object accepts an absent key")
    {
        return;
    }

    // Object.create accepts null for an absent prototype, typed as &Object by js-sys.
    let descriptor: Object = Object::create(JsValue::NULL.unchecked_ref());
    for (key, entry) in [
        ("value", value),
        ("writable", &JsValue::TRUE),
        ("enumerable", &JsValue::TRUE),
        ("configurable", &JsValue::TRUE),
    ] {
        assert!(
            Reflect::set(&descriptor, &key.into(), entry)
                .expect("setting a fresh descriptor field cannot throw"),
            "a fresh null-prototype descriptor accepts each field"
        );
    }
    Object::define_property(target, &name, &descriptor);
}

/// Copies already projected mesh buffers into owned JS typed arrays without validating them.
fn display_arrays(positions: &[f64], normals: &[f64], indices: &[u32]) -> Object {
    let object = Object::new();
    property(&object, "positions", &Float64Array::from(positions));
    property(&object, "normals", &Float64Array::from(normals));
    property(&object, "indices", &Uint32Array::from(indices));
    object
}

/// Maps the JS policy flag to strict or terminal-authorizing context; selection is not consumption.
pub(crate) const fn geometry_context(approximate_512: bool) -> crate::GeometryContext {
    if approximate_512 {
        crate::GeometryContext::APPROXIMATE_512
    } else {
        crate::GeometryContext::STRICT
    }
}

/// Promotes a finite binary64 value exactly; collapses invalid-number errors to `None`.
pub(crate) fn real_from_js(value: f64) -> Option<Real> {
    hreal_from_f64(value).ok()
}

/// Preserves a modeling failure's stable category and display message in a JS Error.
/// Nested native payloads/source objects are not retained by this conversion.
fn geometry_error(error: impl Into<crate::errors::ValidationError>) -> JsValue {
    let error = error.into();
    geometry_exception(&error.to_string(), error.kind())
}

/// Creates a `GeometryError` with its category in `code` and owned diagnostic text.
/// The name and code are own data properties. The result has no native handle.
fn geometry_exception(message: &str, kind: crate::errors::ValidationErrorKind) -> JsValue {
    let exception = js_sys::Error::new(message);
    property(&exception, "name", &"GeometryError".into());
    property(&exception, "code", &kind.as_str().into());
    exception.into()
}

/// Promotes a finite binary64 number exactly or throws an axis/field-named `invalid_input` Error.
fn geometry_scalar(value: f64, name: &str) -> Result<crate::Real, JsValue> {
    real_from_js(value).ok_or_else(|| {
        geometry_exception(
            &format!("{name} must be finite"),
            crate::errors::ValidationErrorKind::InvalidInput,
        )
    })
}

/// Returns a lossy finite binary64 view, or NaN when projection cannot supply one.
/// Rounding/underflow carry no source-error or topology certificate; native data is unchanged.
pub(crate) fn real_to_js(value: &Real) -> f64 {
    hreal_to_f64(value).unwrap_or(f64::NAN)
}

/// Promotes X, then Y, then Z into a native point, naming the first invalid axis in a `GeometryError`.
pub(crate) fn point3_from_js(x: f64, y: f64, z: f64) -> Result<Point3, wasm_bindgen::JsValue> {
    Ok(Point3::new(
        geometry_scalar(x, "x")?,
        geometry_scalar(y, "y")?,
        geometry_scalar(z, "z")?,
    ))
}

/// Promotes X, then Y, then Z into a native vector, naming the first invalid axis in a `GeometryError`.
pub(crate) fn vector3_from_js(
    x: f64,
    y: f64,
    z: f64,
) -> Result<Vector3, wasm_bindgen::JsValue> {
    Ok(Vector3::from_xyz(
        geometry_scalar(x, "x")?,
        geometry_scalar(y, "y")?,
        geometry_scalar(z, "z")?,
    ))
}

/// Exact binary64 `1e-9` fixture threshold for finite-view tests, not a geometry tolerance.
#[cfg(test)]
pub(crate) fn tolerance() -> Real {
    real_from_js(1.0e-9).expect("finite wasm test tolerance")
}

/// Check the generated array types without executing JavaScript imports on the host.
/// Both directions transfer boxed JavaScript values, including for numeric enums.
#[cfg(test)]
#[test]
fn binding_vectors_use_owned_js_value_arrays() {
    use wasm_bindgen::{
        JsValue,
        convert::{FromWasmAbi, IntoWasmAbi, VectorFromWasmAbi, VectorIntoWasmAbi},
        describe::{WasmDescribe, WasmDescribeVector},
    };

    /// Wire representation returned to JavaScript for a boxed array.
    type Outbound = <Box<[JsValue]> as IntoWasmAbi>::Abi;
    /// Wire representation supplied by JavaScript for an owned array.
    type Inbound = <Box<[JsValue]> as FromWasmAbi>::Abi;

    /// Type-check descriptor hooks and the ownership and safety of both conversions.
    fn check<T>()
    where
        T: WasmDescribe + VectorIntoWasmAbi<Abi = Outbound> + VectorFromWasmAbi<Abi = Inbound>,
    {
        let _: fn() = T::describe;
        let _: fn() = <T as WasmDescribeVector>::describe_vector;
        let _: fn(Box<[T]>) -> Outbound = T::vector_into_abi;
        let _: unsafe fn(Inbound) -> Box<[T]> = T::vector_from_abi;
    }

    check::<context_js::GeometryCertaintyJs>();
    check::<context_js::GeometryQueryStatusJs>();
    check::<context_js::ConstructionEvidenceJs>();
    check::<context_js::GeometryBoolResultJs>();
    check::<context_js::GeometryBoundsResultJs>();
    check::<context_js::GeometryMatrixResultJs>();
    check::<context_js::GeometryPlaneResultJs>();
    check::<curve_js::CurveRegionJs>();
    check::<curve_js::CurveBooleanResultJs>();
    check::<curve_js::GeometryMeshResultJs>();
    check::<matrix_js::Matrix4Js>();
    check::<mesh_js::MeshJs>();
    check::<mesh_js::BinaryStlArtifactJs>();
    check::<plane_js::PlaneJs>();
    check::<point_js::Point3Js>();
    check::<vector_js::Vector3Js>();
}
