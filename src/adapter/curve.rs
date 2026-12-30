//! Host-scalar facade over filled XY regions and their mesh conversions.
//!
//! Geometry stays in [`CurveRegion2`]; scalar conversion happens at ingress and
//! explicit output boundaries. Context-bearing operations retain local predicate
//! receipts. [`ScalarCurve::region_profiles`] is a finite display/interchange
//! projection even when the chosen adapter is [`RawReal`].

use super::Aabb3;
use super::mesh::ScalarMesh;
use super::scalar::{
    AdapterError, AdapterResult, F32, F64, I128, RawReal, ScalarAdapter, real2_to_scalar,
    scalar2_to_real, scalar3_to_real,
};
use crate::curve;
use crate::{GeometryContext, GeometryOutcome};
use hypercurve::CurveRegion2;
use hyperlattice::{Matrix4, Vector3};
use hyperreal::Real;
use std::marker::PhantomData;

/// Primitive-scalar boundary over a native filled Hypercurve region.
///
/// Wrapping does not validate or approximate the region. Constructors delegate
/// to the CSG grammar. Select a context at each predicate-bearing step.
/// Use [`GeometryOutcome::and_then`] to retain the weakest certainty along
/// a chain. The native region carries its own topology evidence. Wrapping
/// it cannot reconstruct a discarded operation receipt.
/// Scalar conversion failures and native operation failures remain typed.
#[derive(Clone, Debug)]
pub struct ScalarCurve<A>
where
    A: ScalarAdapter,
{
    /// Authoritative region, including its selected exact boundary definitions.
    inner: CurveRegion2,
    /// Selects scalar conversions without storing an adapter instance.
    _adapter: PhantomData<fn() -> A>,
}

/// Region facade with native-real scalar inputs and outputs.
pub type RawCurveRegion = ScalarCurve<RawReal>;
/// Region facade with exact binary32 ingress and lossy scalar egress.
pub type CurveRegionF32 = ScalarCurve<F32>;
/// Region facade with exact binary64 ingress and lossy scalar egress.
pub type CurveRegionF64 = ScalarCurve<F64>;
/// Region facade with exact integer ingress and checked integer egress.
pub type CurveRegionI128 = ScalarCurve<I128>;

impl<A> ScalarCurve<A>
where
    A: ScalarAdapter,
{
    /// Wrap a native region without conversion or additional topology validation.
    pub fn from_native(inner: CurveRegion2) -> Self {
        Self {
            inner,
            _adapter: PhantomData,
        }
    }

    /// Consume the facade and return its unchanged native region.
    pub fn into_native(self) -> CurveRegion2 {
        self.inner
    }

    /// Borrow the authoritative region without scalar conversion.
    pub const fn native(&self) -> &CurveRegion2 {
        &self.inner
    }

    /// Construct the canonical empty filled region.
    pub fn empty() -> Self {
        Self::from_native(curve::empty())
    }

    /// Fill the square from the origin to `(width, width)`.
    /// A negative width fails. A selected zero gives empty geometry.
    /// The receipt includes any terminal used to decide the width.
    pub fn square(
        width: A::Scalar,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        Ok(curve::square_with_context(A::into_real(width)?, context)?.map(Self::from_native))
    }

    /// Fill the rectangle from the origin to `(width, length)`.
    /// Import X then Y and validate both as nonnegative under the chosen
    /// policy before accepting either zero dimension as empty.
    pub fn rectangle(
        width: A::Scalar,
        length: A::Scalar,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        Ok(curve::rectangle_with_context(
            A::into_real(width)?,
            A::into_real(length)?,
            context,
        )?
        .map(Self::from_native))
    }

    /// Fill the regular polygon centered at the origin with first vertex
    /// `(radius, 0)`. Require at least three segments even for zero radius.
    /// A negative radius fails. Certainty applies to the sampled polygon
    /// and gives no error bound against an analytic disk.
    pub fn circle(
        radius: A::Scalar,
        segments: usize,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        Ok(
            curve::circle_with_context(A::into_real(radius)?, segments, context)?
                .map(Self::from_native),
        )
    }

    /// Import XY rows in order and fill a straight-edged ring.
    /// A repeated closing point is allowed. Empty or malformed rings
    /// fail admission. Use [`Self::empty`] for absence. A refused row
    /// buffer fails before scalar conversion. The receipt includes
    /// contour and region decisions under the selected policy.
    pub fn polygon(
        points: &[[A::Scalar; 2]],
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        let points = map_rows(points, |row| scalar2_to_real::<A>(row.clone()))?;
        Ok(curve::polygon_with_context(&points, context)?.map(Self::from_native))
    }

    /// Apply [`curve::boolean`] directly to the native operands.
    /// Difference subtracts `other` from `self`. An empty result retains
    /// its decision receipt. No conversion to host scalars occurs, and
    /// typed topology or resource failures preserve the modeling cause.
    pub fn boolean(
        &self,
        other: &Self,
        operation: curve::BooleanOp,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        Ok(curve::boolean(&self.inner, &other.inner, operation, context)?
            .map(Self::from_native))
    }

    /// Apply [`curve::transformed`] to the XY plane and keep its receipt.
    /// The planar restriction must be nonsingular and preserve the plane
    /// with constant nonzero homogeneous weight. A zero weight can give an
    /// invalid or unbounded image. Perspective maps are unsupported.
    pub fn transform(
        &self,
        matrix: &Matrix4,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        curve::transformed(&self.inner, matrix, context)
            .map(|outcome| outcome.map(Self::from_native))
            .map_err(AdapterError::from)
    }

    /// Translates with the selected policy, rejecting a nonzero Z image.
    pub fn translate(
        &self,
        x: A::Scalar,
        y: A::Scalar,
        z: A::Scalar,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        self.transform(
            &Matrix4::affine_translation([
                A::into_real(x)?,
                A::into_real(y)?,
                A::into_real(z)?,
            ]),
            context,
        )
    }

    /// Scales with the selected policy after validating all three scalar inputs.
    pub fn scale(
        &self,
        x: A::Scalar,
        y: A::Scalar,
        z: A::Scalar,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        self.transform(
            &Matrix4::affine_nonuniform_scale([
                A::into_real(x)?,
                A::into_real(y)?,
                A::into_real(z)?,
            ]),
            context,
        )
    }

    /// Apply X, then Y, then Z rotations in degrees through planar matrix admission.
    pub fn rotate(
        &self,
        x: A::Scalar,
        y: A::Scalar,
        z: A::Scalar,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Self>> {
        let x = Matrix4::rotation_x(A::into_real(x)?.to_radians());
        let y = Matrix4::rotation_y(A::into_real(y)?.to_radians());
        let z = Matrix4::rotation_z(A::into_real(z)?.to_radians());
        self.transform(&(z * y * x), context)
    }

    /// Compute native bounds with the selected policy, then convert their scalars.
    ///
    /// Native bounds follow [`curve::bounding_box`], including potentially loose
    /// envelopes for algebraic trims. The receipt covers native decisions, not
    /// conversion fidelity. Empty regions yield `None`. Rounded bounds can
    /// fail to enclose the exact source. Scalar export errors propagate.
    pub fn bounding_box(
        &self,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Option<Aabb3<A::Scalar>>>> {
        curve::bounding_box(&self.inner, context)?
            .try_map(|bounds| bounds.map(super::convert_bounds::<A>).transpose())
    }

    /// Extrude along Z using an imported, nonzero signed height.
    ///
    /// Returns the local predicate receipt with native mesh geometry. Exact line
    /// pieces and native endpoints are retained; nonlinear interiors may be sampled
    /// with construction qualifications. See [`curve::try_extrude`] for fidelity.
    pub fn extrude(
        &self,
        height: A::Scalar,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<ScalarMesh<A>>> {
        curve::try_extrude(&self.inner, A::into_real(height)?, context)
            .map(|outcome| outcome.map(ScalarMesh::from_native))
            .map_err(AdapterError::from)
    }

    /// Extrude along an imported vector whose Z component must be nonzero.
    ///
    /// Uses the selected predicate policy and the same profile fidelity contract
    /// as [`Self::extrude`]. Unresolved direction or topology decisions fail typed.
    pub fn extrude_vector(
        &self,
        direction: [A::Scalar; 3],
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<ScalarMesh<A>>> {
        let [x, y, z] = scalar3_to_real::<A>(direction)?;
        curve::try_extrude_vector(&self.inner, Vector3::from_xyz(x, y, z), context)
            .map(|outcome| outcome.map(ScalarMesh::from_native))
            .map_err(AdapterError::from)
    }

    /// Build a segmented swept boundary about Y, with profile X as signed radius.
    ///
    /// The angle is in degrees. Requires at least two segments, or three for a
    /// full turn. Zero and oversized noninteger-turn angles are invalid. Partial
    /// sweeps reject axis-crossing loops and may retain overlapping winding.
    /// See [`curve::revolve`] for signed-radius, full-turn and sampling rules.
    /// The mesh is polyhedral, not an analytic surface of revolution.
    pub fn revolve(
        &self,
        angle_degrees: A::Scalar,
        segments: usize,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<ScalarMesh<A>>> {
        curve::revolve(&self.inner, A::into_real(angle_degrees)?, segments, context)
            .map(|outcome| outcome.map(ScalarMesh::from_native))
            .map_err(AdapterError::from)
    }

    /// Build the regularized union of the sampled revolution pieces about Y.
    ///
    /// Uses [`Self::revolve`]'s angular lattice and angle domain, but admits
    /// axis-crossing partial profiles and counts overlapping material once.
    /// Point/edge contacts can remain nonmanifold. See [`curve::revolve_solid`];
    /// its predicate receipt does not certify analytic-surface fidelity.
    pub fn revolve_solid(
        &self,
        angle_degrees: A::Scalar,
        segments: usize,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<ScalarMesh<A>>> {
        curve::revolve_solid(&self.inner, A::into_real(angle_degrees)?, segments, context)
            .map(|outcome| outcome.map(ScalarMesh::from_native))
            .map_err(AdapterError::from)
    }

    /// Export sampled material and hole rings for display or interchange.
    ///
    /// First projects every boundary to `f64` through [`curve::try_finite_profiles`]
    /// using [`curve::SAMPLED_PROFILE_CHORD_ERROR`], then imports those binary values
    /// to `Real` and exports them through `A`. Even `RawReal` therefore describes
    /// the projected points, not the original exact curves. Integer export can fail.
    /// The local predicate receipt does not certify fidelity after scalar export.
    /// Refused material, hole or coordinate tables return a construction
    /// error before any partial projection can reach the caller.
    pub fn region_profiles(
        &self,
        context: GeometryContext,
    ) -> AdapterResult<GeometryOutcome<Vec<RegionProfile<A::Scalar>>>> {
        curve::try_finite_profiles(&self.inner, context)
            .map_err(AdapterError::from)?
            .try_map(|profiles| {
                map_rows(&profiles, |profile| {
                    let exterior =
                        map_rows(profile.material().points(), |p| finite2_to_scalar::<A>(*p))?;
                    let holes = map_rows(profile.holes(), |hole| {
                        map_rows(hole.points(), |p| finite2_to_scalar::<A>(*p))
                    })?;
                    Ok(RegionProfile { exterior, holes })
                })
            })
    }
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

/// One projected material ring with its projected hole rings.
///
/// Produced by [`ScalarCurve::region_profiles`]; these host-scalar coordinates
/// are a finite view, not retained exact curve supports or a new topology proof.
#[derive(Clone, Debug, PartialEq)]
pub struct RegionProfile<S> {
    /// XY vertices of the projected material boundary.
    pub exterior: Vec<[S; 2]>,
    /// XY vertex rings of the projected holes associated with that material.
    pub holes: Vec<Vec<[S; 2]>>,
}

/// Reimport finite-projection coordinates exactly as binary rationals, then export
/// through `A`. This cannot recover the source geometry lost during projection.
fn finite2_to_scalar<A: ScalarAdapter>(point: [f64; 2]) -> AdapterResult<[A::Scalar; 2]> {
    let [x, y] = point;
    real2_to_scalar::<A>(&[
        Real::try_from(x).map_err(AdapterError::from)?,
        Real::try_from(y).map_err(AdapterError::from)?,
    ])
}
