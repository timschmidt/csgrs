//! JavaScript wrapper around native [`hypercurve::CurveRegion2`].
//!
//! Native regions remain authoritative through modeling and Boolean operations.
//! JS numbers enter as exact finite binary64 values; sampled constructors and
//! finite profile/array exports have their own source-fidelity limits. JavaScript
//! counts must be finite integers in `0..=u32::MAX` before native validation,
//! even for empty profiles and collapsed shapes.
//! Context outcomes expose consumed predicate certainty, not an independent proof
//! of source fidelity. Profile conversion, scalar ingress and modeling
//! failures throw host-owned `GeometryError` objects.

use crate::curve;
use crate::errors::{ValidationError, ValidationErrorKind};
use crate::wasm::{
    context_js::{
        GeometryBoolResultJs, GeometryBoundsResultJs, GeometryCertaintyJs,
        GeometryQueryStatusJs,
    },
    display_arrays, geometry_context, geometry_error, geometry_exception, geometry_scalar,
    property,
};
use crate::wasm::{
    matrix_js::Matrix4Js, mesh_js::MeshJs, point_js::Point3Js, real_from_js, real_to_js,
};
use crate::{GeometryCertainty, GeometryOutcome, TriangleMesh};
use hypercurve::{Contour2, CurveCertainty, CurveRegion2};
use hyperlattice::Real;
use hyperlimit::PredicatePolicy;
use js_sys::{Array, Object};
use serde::Deserialize;
use serde_wasm_bindgen::{from_value, to_value};
use wasm_bindgen::prelude::*;

/// Preserve the native receipt on all completed locations. Only an undecided
/// predicate becomes an unresolved query. Other blockers must reach the host
/// exception boundary with their original operation and failure kind.
fn planar_query_result(
    result: Result<GeometryOutcome<curve::RegionPointLocation>, ValidationError>,
) -> Result<GeometryBoolResultJs, ValidationError> {
    match result {
        Ok(outcome) => Ok(outcome.into()),
        Err(error) => {
            if let ValidationError::ExactCurve(hypercurve::ExactCurveError::Blocked(blocker)) =
                &error
                && error.kind() == ValidationErrorKind::Undecided
            {
                return Ok(GeometryBoolResultJs::unresolved(
                    GeometryQueryStatusJs::Uncertain,
                    format!("{:?}", blocker.reason()),
                ));
            }
            Err(error)
        },
    }
}

/// An exhausted native point query must reach the exception path with its
/// resource category. Repeat with a fresh budget before crossing into JS.
#[test]
fn planar_query_budget_failure_preserves_the_cause_and_allows_retry() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let square = curve::square(2).unwrap();
    for approximate in [false, true] {
        let query = || curve::classify_xy(&square, 1, 1, geometry_context(approximate));
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
            let error = query().unwrap_err();
            assert!(
                matches!(&error, ValidationError::ExactCurve(hypercurve::ExactCurveError::Blocked(blocker))
                if blocker.operation() == hypercurve::CurveOperation2::Classification
                && blocker.reason() == hypercurve::UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(error.kind(), ValidationErrorKind::ResourceExhausted);
            assert_eq!(planar_query_result(Err(error.clone())).err(), Some(error));
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = planar_query_result(query()).unwrap();
        assert_eq!(retry.status(), GeometryQueryStatusJs::Decided);
        assert_eq!(retry.value(), Some(true));
        assert_eq!(retry.certainty(), Some(GeometryCertaintyJs::Certified));
    }
}

/// Attaches the local decision receipt to a fresh display record, independently of policy choice.
fn display_certainty(object: &Object, certainty: GeometryCertainty) {
    property(
        object,
        "approximate512Consumed",
        &(certainty == GeometryCertainty::Approximate512Consumed).into(),
    );
    property(
        object,
        "certainty",
        &GeometryCertaintyJs::from(certainty).into(),
    );
}

/// Finite polygon-with-holes record accepted by profile import.
/// No exact curve definition, root selection, chord-error metadata or receipt is stored here.
#[derive(Debug, Deserialize)]
#[serde(rename_all = "camelCase")]
struct RegionProfileJs {
    /// Finite XY ring declared as material; native admission owns topology validation.
    material: Vec<[f64; 2]>,
    /// Finite XY rings declared as holes; ingress flattens these across profiles.
    holes: Vec<Vec<[f64; 2]>>,
}

/// Promotes finite ring coordinates exactly in vertex/X/Y order, naming the invalid field.
/// Does not itself close or validate a contour, remove duplicates or recover a sampled source.
fn promote_ring(points: Vec<[f64; 2]>, label: &str) -> Result<Vec<[Real; 2]>, JsValue> {
    points
        .into_iter()
        .enumerate()
        .map(|(index, [x, y])| {
            Ok([
                real_from_js(x).ok_or_else(|| {
                    geometry_exception(
                        &format!("{label}[{index}] has invalid x"),
                        ValidationErrorKind::InvalidInput,
                    )
                })?,
                real_from_js(y).ok_or_else(|| {
                    geometry_exception(
                        &format!("{label}[{index}] has invalid y"),
                        ValidationErrorKind::InvalidInput,
                    )
                })?,
            ])
        })
        .collect()
}

/// Failure to encode an already projected native profile is an output failure.
fn profile_encoding_error(error: serde_wasm_bindgen::Error) -> JsValue {
    geometry_exception(&error.to_string(), ValidationErrorKind::Geometry)
}

/// Owned native filled region, including holes, disconnected components and canonical emptiness.
/// Finite exports are views; native conversions and operations do not replace this carrier with them.
#[cfg_attr(doc, csgrs_wasm_docs::export)]
#[wasm_bindgen]
pub struct CurveRegionJs {
    /// Authoritative region and its retained native evidence/caches.
    pub(crate) inner: CurveRegion2,
}

/// JavaScript-facing curve Boolean value and aggregate predicate certainty.
#[cfg_attr(doc, csgrs_wasm_docs::export)]
#[wasm_bindgen]
pub struct CurveBooleanResultJs {
    /// Completed native region, including successful empty geometry.
    region: CurveRegion2,
    /// Consumed operation certainty, separate from fidelity to an authored source.
    certainty: CurveCertainty,
}

/// JavaScript-facing mesh value and aggregate predicate certainty.
#[cfg_attr(doc, csgrs_wasm_docs::export)]
#[wasm_bindgen]
pub struct GeometryMeshResultJs {
    /// Completed mesh, retaining its own native construction qualifications.
    mesh: TriangleMesh,
    /// Operation-local certainty, independent of the mesh's inherited history.
    certainty: GeometryCertainty,
}

impl From<CurveRegion2> for CurveRegionJs {
    /// Moves a native region into the wrapper without projection or additional validation.
    fn from(inner: CurveRegion2) -> Self {
        Self { inner }
    }
}

impl From<GeometryOutcome<CurveRegion2>> for CurveBooleanResultJs {
    /// Moves region and local receipt together, mapping both certainty variants without upgrading them.
    fn from(outcome: GeometryOutcome<CurveRegion2>) -> Self {
        Self {
            region: outcome.value,
            certainty: match outcome.certainty {
                GeometryCertainty::Certified => CurveCertainty::Certified,
                GeometryCertainty::Approximate512Consumed => {
                    CurveCertainty::Approximate512Consumed
                },
            },
        }
    }
}

impl From<GeometryOutcome<TriangleMesh>> for GeometryMeshResultJs {
    /// Moves mesh and local receipt together; does not synthesize mesh history from that receipt.
    fn from(outcome: GeometryOutcome<TriangleMesh>) -> Self {
        Self {
            mesh: outcome.value,
            certainty: outcome.certainty,
        }
    }
}

#[wasm_bindgen]
impl CurveBooleanResultJs {
    /// Returns the retained operation certainty.
    #[wasm_bindgen(getter)]
    pub fn certainty(&self) -> GeometryCertaintyJs {
        self.certainty.into()
    }

    /// Reports actual terminal consumption, not merely selection of the approximate policy.
    #[wasm_bindgen(getter, js_name = approximate512Consumed)]
    pub fn approximate_512_consumed(&self) -> bool {
        self.certainty == CurveCertainty::Approximate512Consumed
    }

    /// Consumes this outcome handle and returns the native region without the separate receipt.
    /// Inspect certainty first; retained region evidence is moved unchanged.
    #[wasm_bindgen(js_name = intoRegion)]
    pub fn into_region(self) -> CurveRegionJs {
        self.region.into()
    }
}

#[wasm_bindgen]
impl GeometryMeshResultJs {
    /// Returns the mesh operation's local predicate certainty.
    #[wasm_bindgen(getter)]
    pub fn certainty(&self) -> GeometryCertaintyJs {
        self.certainty.into()
    }

    /// Reports whether this operation consumed the authorized approximate terminal.
    #[wasm_bindgen(getter, js_name = approximate512Consumed)]
    pub fn approximate_512_consumed(&self) -> bool {
        self.certainty == GeometryCertainty::Approximate512Consumed
    }

    /// Consumes the outcome handle and returns its mesh, dropping the separate local receipt.
    /// The mesh's existing construction qualifications remain queryable through `constructionEvidence`.
    #[wasm_bindgen(js_name = intoMesh)]
    pub fn into_mesh(self) -> MeshJs {
        self.mesh.into()
    }
}

/// Runs a region closure through [`hypercurve::evaluate_under`] with the selected policy.
/// Keep the evaluated certainty on success and the modeling category on failure.
/// Selecting the approximate policy does not imply terminal consumption.
fn region_result(
    approximate_512: bool,
    operation: impl FnOnce() -> hypercurve::ExactCurveResult<CurveRegion2>,
) -> Result<CurveBooleanResultJs, JsValue> {
    let policy = if approximate_512 {
        PredicatePolicy::APPROXIMATE_512
    } else {
        PredicatePolicy::STRICT
    };
    let provisional = hypercurve::evaluate_under(policy, operation);
    let certainty = provisional.certainty();
    let region = provisional.into_unverified();
    region
        .map(|region| CurveBooleanResultJs { region, certainty })
        .map_err(geometry_error)
}

#[wasm_bindgen]
impl CurveRegionJs {
    /// Constructs the canonical empty filled region, usable by subsequent native operations.
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        curve::empty().into()
    }

    /// Imports an array of `{material, holes}` finite XY-ring records as new polygonal geometry.
    /// Coordinates are promoted exactly, then native contour validation runs before
    /// the selected-policy region closure. Material/hole roles are flattened across
    /// records; native admission validates and reconstructs their topology.
    /// An empty list yields an empty region. Malformed records and nonfinite
    /// coordinates throw `invalid_input`. Native failures keep their modeling
    /// category. Records contain no evidence of a preceding analytic source.
    #[wasm_bindgen(js_name = fromRegionProfiles)]
    pub fn from_region_profiles(
        value: JsValue,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        let profiles: Vec<RegionProfileJs> = from_value(value).map_err(|error| {
            geometry_exception(&error.to_string(), ValidationErrorKind::InvalidInput)
        })?;
        let mut materials = Vec::with_capacity(profiles.len());
        let mut holes = Vec::new();
        for (profile_index, profile) in profiles.into_iter().enumerate() {
            let material = promote_ring(
                profile.material,
                &format!("profiles[{profile_index}].material"),
            )?;
            materials.push(Contour2::from_real_ring(&material).map_err(geometry_error)?);
            for (hole_index, hole) in profile.holes.into_iter().enumerate() {
                let hole = promote_ring(
                    hole,
                    &format!("profiles[{profile_index}].holes[{hole_index}]"),
                )?;
                holes.push(Contour2::from_real_ring(&hole).map_err(geometry_error)?);
            }
        }
        region_result(approximate_512, || {
            CurveRegion2::try_from_native_contours(materials, holes)
        })
    }

    /// Returns `{profiles, certainty, approximate512Consumed}` with finite XY rings and native ownership.
    /// Uses [`curve::try_finite_profiles`]'s `1e-3` chord-error request and projects
    /// every coordinate, including exact line vertices. Record conversion omits
    /// chord-error metadata and source history; the receipt covers native decisions,
    /// not post-projection topology/fidelity. Empty geometry yields no profiles.
    /// Native failures keep their modeling category. Record encoding failures
    /// throw `geometry_failure`. Each record owns its material and hole fields.
    #[wasm_bindgen(js_name = toRegionProfiles)]
    pub fn to_region_profiles(&self, approximate_512: bool) -> Result<JsValue, JsValue> {
        let outcome =
            curve::try_finite_profiles(&self.inner, geometry_context(approximate_512))
                .map_err(geometry_error)?;
        let profiles = Array::new();
        for profile in outcome.value {
            let record = Object::new();
            let holes = profile
                .holes()
                .iter()
                .map(|hole| hole.points())
                .collect::<Vec<_>>();
            property(
                &record,
                "material",
                &to_value(profile.material().points()).map_err(profile_encoding_error)?,
            );
            property(
                &record,
                "holes",
                &to_value(&holes).map_err(profile_encoding_error)?,
            );
            profiles.push(&record);
        }
        let result = Object::new();
        property(&result, "profiles", &profiles);
        display_certainty(&result, outcome.certainty);
        Ok(result.into())
    }

    /// Reports native region emptiness without sampling or generating display triangles.
    #[wasm_bindgen(js_name = isEmpty)]
    pub fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }

    /// Triangulates the modeled XY region and copies display positions, normals and indices into JS arrays.
    /// Returns Float64Array XYZ positions with Z zero, constant +Z normals,
    /// Uint32Array indices and local certainty fields. Native triangulation follows
    /// [`curve::try_triangulate`]'s mixed exact/sampled boundary contract.
    /// Position views can round or become NaN; index casts are unchecked on a
    /// wider host. Mesh construction history is not exported in this object, and
    /// no post-projection topology check occurs. Arrays and receipt are own fields.
    #[wasm_bindgen(js_name = toArrays)]
    pub fn to_arrays(&self, approximate_512: bool) -> Result<Object, JsValue> {
        let outcome = curve::try_triangulate(&self.inner, geometry_context(approximate_512))
            .map_err(geometry_error)?;
        let mesh = outcome.value;
        let positions = mesh
            .positions
            .iter()
            .flat_map(|point| [real_to_js(&point.x), real_to_js(&point.y), 0.0])
            .collect::<Vec<_>>();
        let normals = (0..mesh.positions.len())
            .flat_map(|_| [0.0, 0.0, 1.0])
            .collect::<Vec<_>>();
        let indices = mesh
            .triangles
            .iter()
            .flat_map(|triangle| triangle.indices().map(|index| index as u32))
            .collect::<Vec<_>>();
        let object = display_arrays(&positions, &normals, &indices);
        display_certainty(&object, outcome.certainty);
        Ok(object)
    }

    /// Returns the regularized native union with selected-policy certainty.
    /// Failures throw a categorized `GeometryError`.
    pub fn union(
        &self,
        other: &Self,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        region_result(approximate_512, || {
            self.inner
                .boolean_region(&other.inner, hypercurve::BooleanOp::Union)
        })
    }

    /// Returns regularized `self` minus `other` with selected-policy certainty.
    /// Failures throw a categorized `GeometryError`.
    pub fn difference(
        &self,
        other: &Self,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        region_result(approximate_512, || {
            self.inner
                .boolean_region(&other.inner, hypercurve::BooleanOp::Difference)
        })
    }

    /// Returns the regularized native intersection with selected-policy certainty.
    /// Failures throw a categorized `GeometryError`.
    pub fn intersection(
        &self,
        other: &Self,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        region_result(approximate_512, || {
            self.inner
                .boolean_region(&other.inner, hypercurve::BooleanOp::Intersection)
        })
    }

    /// Returns the regularized native symmetric difference with selected-policy certainty.
    /// Failures throw a categorized `GeometryError`.
    pub fn xor(
        &self,
        other: &Self,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        region_result(approximate_512, || {
            self.inner
                .boolean_region(&other.inner, hypercurve::BooleanOp::Xor)
        })
    }

    /// Applies [`curve::transformed`]'s nonsingular planar restriction of a homogeneous matrix strictly.
    /// Constant nonzero weight is divided out; perspective/out-of-plane maps fail,
    /// including for empty input. Returns no separate operation receipt.
    pub fn transform(&self, matrix: &Matrix4Js) -> Result<Self, JsValue> {
        curve::transformed(&self.inner, &matrix.inner)
            .map(Into::into)
            .map_err(geometry_error)
    }

    /// Translates by exactly promoted finite XY offsets under strict native decisions, without a separate receipt.
    pub fn translate(&self, x: f64, y: f64) -> Result<Self, JsValue> {
        curve::translated(
            &self.inner,
            geometry_scalar(x, "x")?,
            geometry_scalar(y, "y")?,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    /// Rotates counterclockwise about the origin by finite degrees with native trig and strict decisions.
    /// Returns geometry without a separate receipt; it does not rotate display chords in binary64.
    pub fn rotate(&self, degrees: f64) -> Result<Self, JsValue> {
        curve::rotated(&self.inner, geometry_scalar(degrees, "degrees")?)
            .map(Into::into)
            .map_err(geometry_error)
    }

    /// Scales about the origin strictly; finite factors must be nonzero even for empty input.
    /// Negative factors reflect the region with native filled-side handling; no separate receipt is returned.
    pub fn scale(&self, x: f64, y: f64) -> Result<Self, JsValue> {
        curve::scaled(
            &self.inner,
            geometry_scalar(x, "x")?,
            geometry_scalar(y, "y")?,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    /// Applies [`curve::transformed_with_context`]'s planar matrix contract and retains operation certainty.
    /// The full 4-by-4 matrix need not be invertible if its XY-plane restriction is nonsingular.
    #[wasm_bindgen(js_name = transformWithContext)]
    pub fn transform_with_context(
        &self,
        matrix: &Matrix4Js,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        let context = geometry_context(approximate_512);
        curve::transformed_with_context(&self.inner, &matrix.inner, context)
            .map(Into::into)
            .map_err(geometry_error)
    }

    /// Translates by finite XY offsets under the chosen native policy and returns the consumed certainty.
    #[wasm_bindgen(js_name = translateWithContext)]
    pub fn translate_with_context(
        &self,
        x: f64,
        y: f64,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        let context = geometry_context(approximate_512);
        curve::translated_with_context(
            &self.inner,
            geometry_scalar(x, "x")?,
            geometry_scalar(y, "y")?,
            context,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    /// Rotates by finite counterclockwise degrees about the origin and retains selected-policy certainty.
    #[wasm_bindgen(js_name = rotateWithContext)]
    pub fn rotate_with_context(
        &self,
        degrees: f64,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        let context = geometry_context(approximate_512);
        curve::rotated_with_context(&self.inner, geometry_scalar(degrees, "degrees")?, context)
            .map(Into::into)
            .map_err(geometry_error)
    }

    /// Applies finite nonzero axis factors, including reflections, and retains native decision certainty.
    /// A zero factor fails even for an empty region.
    #[wasm_bindgen(js_name = scaleWithContext)]
    pub fn scale_with_context(
        &self,
        x: f64,
        y: f64,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        let context = geometry_context(approximate_512);
        curve::scaled_with_context(
            &self.inner,
            geometry_scalar(x, "x")?,
            geometry_scalar(y, "y")?,
            context,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    /// Locates a finite binary64 point using strict (false) or approximate-512
    /// (true) policy. Inside and outside have Boolean values. A boundary has
    /// certainty and no value. An undecided predicate has only a reason.
    /// Invalid inputs, resource failures and unsupported operations throw
    /// `GeometryError`. Empty regions can still require approximate permission.
    #[wasm_bindgen(js_name = classifyXY)]
    pub fn classify_xy(
        &self,
        x: f64,
        y: f64,
        approximate_512: bool,
    ) -> Result<GeometryBoolResultJs, JsValue> {
        planar_query_result(curve::classify_xy(
            &self.inner,
            geometry_scalar(x, "x")?,
            geometry_scalar(y, "y")?,
            geometry_context(approximate_512),
        ))
        .map_err(geometry_error)
    }

    /// Returns native bounds and local certainty; successful empty geometry has no corner values.
    /// Numeric getters on the returned native corners are separate lossy views.
    #[wasm_bindgen(js_name = boundingBoxWithContext)]
    pub fn bounding_box_with_context(
        &self,
        approximate_512: bool,
    ) -> Result<GeometryBoundsResultJs, JsValue> {
        curve::bounding_box_with_context(&self.inner, geometry_context(approximate_512))
            .map(Into::into)
            .map_err(geometry_error)
    }

    /// Extrudes from Z zero to finite signed nonzero height, retaining local certainty and mesh history.
    /// Validates height even for empty input; uses [`curve::try_extrude`]'s mixed
    /// exact/sampled profiles and mesh checks, not an analytic-source fidelity proof.
    pub fn extrude(
        &self,
        height: f64,
        approximate_512: bool,
    ) -> Result<GeometryMeshResultJs, JsValue> {
        curve::try_extrude(
            &self.inner,
            geometry_scalar(height, "height")?,
            geometry_context(approximate_512),
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    /// Consumes the supplied point handles and sweeps along their native 3D positions.
    /// Uses [`curve::try_sweep`]'s minimal-rotation frames, adjacent-point coalescing,
    /// closed-loop seam and fixed triangle bands. Revisited points/reversals fail;
    /// parameters are checked even for empty profiles. Retains certainty and mesh
    /// history, without a total work bound or proof of an embedded analytic sweep.
    /// Native frame and mesh reservation failures throw `resource_unavailable`.
    pub fn sweep(
        &self,
        path: Vec<Point3Js>,
        approximate_512: bool,
    ) -> Result<GeometryMeshResultJs, JsValue> {
        let path = path.into_iter().map(|point| point.inner).collect::<Vec<_>>();
        curve::try_sweep(&self.inner, &path, geometry_context(approximate_512))
            .map(Into::into)
            .map_err(geometry_error)
    }

    /// Constructs `[0,width] × [0,height]` strictly from finite nonnegative dimensions.
    /// A zero dimension yields canonical empty only after both inputs are validated.
    pub fn rectangle(width: f64, height: f64) -> Result<Self, JsValue> {
        curve::rectangle(
            geometry_scalar(width, "width")?,
            geometry_scalar(height, "height")?,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    /// Constructs an origin-corner square from a finite nonnegative width; zero yields canonical empty.
    pub fn square(width: f64) -> Result<Self, JsValue> {
        curve::square(geometry_scalar(width, "width")?)
            .map(Into::into)
            .map_err(geometry_error)
    }

    /// Constructs the triangle `(0,0),(width,0),(0,height)` from finite nonnegative dimensions.
    /// Zero dimensions yield empty only after both inputs are validated strictly.
    #[wasm_bindgen(js_name = rightTriangle)]
    pub fn right_triangle(width: f64, height: f64) -> Result<Self, JsValue> {
        curve::right_triangle(
            geometry_scalar(width, "width")?,
            geometry_scalar(height, "height")?,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }
}

counted_bindings! { CurveRegionJs;
    #[doc = "Builds [`curve::revolve`]'s segmented swept boundary about Y from finite signed degrees."]
    #[doc = "X is signed radius. Requires at least two segments for a partial turn or"]
    #[doc = "three for full coverage; zero and oversized noninteger turns fail before"]
    #[doc = "empty handling. Partial loops crossing the axis fail. The sampled result"]
    #[doc = "and its receipt do not imply an analytic or embedded solid; use `revolveSolid`"]
    #[doc = "for regularized partial material. A nonfinite angle throws `invalid_input`."]
    #[doc = "Unaddressable wall buffers throw `resource_exhausted` and refused"]
    #[doc = "reservations throw `resource_unavailable`. There is no total memory bound."]
    #[js_export(js_revolve, revolve)]
    pub fn revolve(
        &self,
        angle_degrees: f64,
        segments: usize,
        approximate_512: bool,
    ) -> Result<GeometryMeshResultJs, JsValue> {
        curve::revolve(
            &self.inner,
            geometry_scalar(angle_degrees, "angleDegrees")?,
            segments,
            geometry_context(approximate_512),
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Builds [`curve::revolve_solid`]'s regularized material from a segmented Y-axis revolution."]
    #[doc = "Admits axis-crossing profiles and resolves overlapping pieces through native"]
    #[doc = "arrangement. Shares `revolve`'s angle/count domain; closed-PWN output can"]
    #[doc = "have a nonmanifold boundary. A nonfinite angle throws `invalid_input`."]
    #[doc = "Uses the same checked profile and wall buffers as `revolve`. Union and"]
    #[doc = "validation can report further storage failures."]
    #[js_export(js_revolve_solid, revolveSolid)]
    pub fn revolve_solid(
        &self,
        angle_degrees: f64,
        segments: usize,
        approximate_512: bool,
    ) -> Result<GeometryMeshResultJs, JsValue> {
        curve::revolve_solid(
            &self.inner,
            geometry_scalar(angle_degrees, "angleDegrees")?,
            segments,
            geometry_context(approximate_512),
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Connects `slices + 1` sections with linearly varying height, degree twist and XY scale."]
    #[doc = "Requires nonzero finite height, at least one slice and both end scales"]
    #[doc = "positive or both zero (an apex). Uses [`curve::extrude_twisted`]'s fixed"]
    #[doc = "triangle bands and validation; self-overlap is not regularized. Scalar"]
    #[doc = "ingress failures throw `invalid_input`. The section table must fit even for empty"]
    #[doc = "profiles, which skip allocation. Overflow throws `resource_exhausted` and"]
    #[doc = "a refused reservation throws `resource_unavailable`. No total work bound is added."]
    #[js_export(js_extrude_twisted, extrudeTwisted)]
    pub fn extrude_twisted(
        &self,
        height: f64,
        twist_degrees: f64,
        end_scale_x: f64,
        end_scale_y: f64,
        slices: usize,
        approximate_512: bool,
    ) -> Result<GeometryMeshResultJs, JsValue> {
        curve::extrude_twisted(
            &self.inner,
            geometry_scalar(height, "height")?,
            geometry_scalar(twist_degrees, "twistDegrees")?,
            [
                geometry_scalar(end_scale_x, "endScaleX")?,
                geometry_scalar(end_scale_y, "endScaleY")?,
            ],
            slices,
            geometry_context(approximate_512),
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Constructs a regular polygon centered at the origin, starting at `(radius,0)` counterclockwise."]
    #[doc = "Requires finite nonnegative radius and at least three segments, even at zero"]
    #[doc = "radius. Native exact samples are joined by chords, not analytic circular arcs."]
    #[js_export(js_circle, circle)]
    pub fn circle(radius: f64, segments: usize) -> Result<Self, JsValue> {
        curve::circle(geometry_scalar(radius, "radius")?, segments)
            .map(Into::into)
            .map_err(geometry_error)
    }

    #[doc = "Constructs an origin-centered sampled ellipse using full finite nonnegative axis lengths."]
    #[doc = "Requires at least three segments even for collapsed input; samples start at"]
    #[doc = "`(width/2,0)`. Straight chords carry no analytic ellipse error guarantee."]
    #[js_export(js_ellipse, ellipse)]
    pub fn ellipse(width: f64, height: f64, segments: usize) -> Result<Self, JsValue> {
        curve::ellipse(
            geometry_scalar(width, "width")?,
            geometry_scalar(height, "height")?,
            segments,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Constructs an origin-centered regular polygon with finite nonnegative circumradius and at least three sides."]
    #[doc = "Starts on positive X and traverses counterclockwise; zero radius yields empty after validation."]
    #[js_export(js_regular_ngon, regularNgon)]
    pub fn regular_ngon(sides: usize, radius: f64) -> Result<Self, JsValue> {
        curve::regular_ngon(sides, geometry_scalar(radius, "radius")?)
            .map(Into::into)
            .map_err(geometry_error)
    }

    #[doc = "Constructs a polygon alternating radii, with `points` outer tips and twice as many vertices."]
    #[doc = "Requires at least three tips and finite `outer_radius > inner_radius > 0`;"]
    #[doc = "starts on positive X. This is a simple alternating-radius boundary, not a crossing star path."]
    #[js_export(js_star, star)]
    pub fn star(points: usize, outer_radius: f64, inner_radius: f64) -> Result<Self, JsValue> {
        curve::star(
            points,
            geometry_scalar(outer_radius, "outerRadius")?,
            geometry_scalar(inner_radius, "innerRadius")?,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Joins an origin tip to a sampled upper semicircle as specified by [`curve::teardrop`]."]
    #[doc = "Requires positive finite dimensions, `length > width/2` and at least two"]
    #[doc = "semicircle chords. The top reaches length only when its angular sample is present."]
    #[js_export(js_teardrop, teardrop)]
    pub fn teardrop(width: f64, length: f64, segments: usize) -> Result<Self, JsValue> {
        curve::teardrop(
            geometry_scalar(width, "width")?,
            geometry_scalar(length, "length")?,
            segments,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Constructs [`curve::egg`]'s chordal profile, centered by its sampled bounds."]
    #[doc = "Requires positive finite dimensions and at least three samples; normalized"]
    #[doc = "sample extrema, not continuous extrema, establish the requested dimensions."]
    #[js_export(js_egg, egg)]
    pub fn egg(width: f64, length: f64, segments: usize) -> Result<Self, JsValue> {
        curve::egg(
            geometry_scalar(width, "width")?,
            geometry_scalar(length, "length")?,
            segments,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Subtracts concentric sampled polygons with selected-policy certainty."]
    #[doc = "Requires positive finite inner diameter/thickness and at least three segments."]
    #[doc = "Thickness adds to circumradius; edge separation is `thickness*cos(pi/segments)`."]
    #[doc = "See [`curve::ring`] for the polygonal annulus contract."]
    #[js_export(js_ring, ring)]
    pub fn ring(
        inner_diameter: f64,
        thickness: f64,
        segments: usize,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        curve::ring(
            geometry_scalar(inner_diameter, "innerDiameter")?,
            geometry_scalar(thickness, "thickness")?,
            segments,
            geometry_context(approximate_512),
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Constructs [`curve::heart`]'s sampled polygon normalized to `[0,width] × [0,height]`."]
    #[doc = "Requires positive finite dimensions and at least eight samples; no analytic-curve bound is supplied."]
    #[js_export(js_heart, heart)]
    pub fn heart(width: f64, height: f64, segments: usize) -> Result<Self, JsValue> {
        curve::heart(
            geometry_scalar(width, "width")?,
            geometry_scalar(height, "height")?,
            segments,
        )
        .map(Into::into)
        .map_err(geometry_error)
    }

    #[doc = "Subtracts an X-shifted sampled inner circle with selected-policy certainty."]
    #[doc = "Requires finite `outer_radius > inner_radius > 0`, finite offset and at least"]
    #[doc = "six segments. Offset has no overlap/sign restriction, so the result need not"]
    #[doc = "look crescent-shaped; see [`curve::crescent`]."]
    #[js_export(js_crescent, crescent)]
    pub fn crescent(
        outer_radius: f64,
        inner_radius: f64,
        offset: f64,
        segments: usize,
        approximate_512: bool,
    ) -> Result<CurveBooleanResultJs, JsValue> {
        curve::crescent(
            geometry_scalar(outer_radius, "outerRadius")?,
            geometry_scalar(inner_radius, "innerRadius")?,
            geometry_scalar(offset, "offset")?,
            segments,
            geometry_context(approximate_512),
        )
        .map(Into::into)
        .map_err(geometry_error)
    }
}

impl Default for CurveRegionJs {
    /// Constructs the same canonical empty region as the JS constructor.
    fn default() -> Self {
        Self::new()
    }
}
