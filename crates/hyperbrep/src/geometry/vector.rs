//! Exact spatial vectors with a represented view or a retained joint source.

use super::*;
use hypercurve::{CurvePointRationalForm2, CurveVector2};
use hyperreal::RealSign;
use triomphe::Arc;

mod algebra;
#[cfg(test)]
mod storage;

/// An exact spatial vector, including derivatives at selected parameters.
///
/// Retained vectors keep their common source through linear queries and affine
/// transport. Independent coordinate roots are never substituted for it.
/// [`Self::try_coordinates`] is only a narrower borrowed view; absence of that
/// view does not make a vector invalid or approximate. A tangent direction
/// need not be a unit vector or have the magnitude of a parameter derivative.
///
/// Joint queries borrow the coordinate forms and proved positive divisor.
/// When a new vector needs its own copy, a refused coefficient grid or
/// row is reported through [`GeometryError::PlanarCurve`] with a
/// [`hypercurve::UncertaintyReason::StorageUnavailable`] blocker.
/// Cloning a retained vector shares its immutable definition, including
/// any grids. Refusal of storage for a new spatial definition returns
/// `GeometryError::Numeric(Problem::Exhausted)`. This check does not
/// cover nested scalar operations or planar evaluation.
#[derive(Clone, Debug)]
pub struct GeometricVector3 {
    /// Coordinate storage or the retained definition used to decide spatial queries.
    data: VectorData3,
}

/// Exact vector definitions consumed by spatial comparisons and linear transforms.
#[derive(Clone, Debug)]
enum VectorData3 {
    /// Three directly accessible exact scalars.
    Represented(
        /// Cartesian components in the spatial frame.
        Vector3,
    ),
    /// Planar vector lifted through two spatial basis directions.
    Planar(
        /// Common planar selection and its linear embedding.
        Arc<PlanarVector3>,
    ),
    /// A derivative retained in the native rational curve's parameter chart.
    NativeDerivative(
        /// Curve, differential order and optional affine transport.
        Arc<NativeDerivative3>,
    ),
    /// Coordinate queries sharing exact point-form evidence.
    Joint(
        /// Three spatial coordinates evaluated as rational forms of the selected source.
        Arc<JointVector3>,
    ),
    /// Vector divided by a positive square root.
    RootScaled(
        /// Exact numerator and the guarded squared divisor.
        Arc<RootScaledVector3>,
    ),
}

/// Cartesian components expressed in the scalar fields of the retained point forms.
#[derive(Debug)]
struct JointVector3 {
    /// Three rational forms in x, y, z order, including their denominator guards.
    coordinates: [CurvePointRationalForm2; 3],
}

/// A rational form proved strictly positive at its selected source.
#[derive(Clone, Debug)]
struct PositiveForm(
    /// Squared divisor whose positive root supplies the scale.
    CurvePointRationalForm2,
);

/// Exact vector quotient used for normalization and products of normalized vectors.
#[derive(Debug)]
struct RootScaledVector3 {
    /// Numerator in the original vector's selected field.
    source: GeometricVector3,
    /// Positive radicand shared by all three coordinate denominators.
    divisor_squared: PositiveForm,
}

/// The spatial vector dx·u + dy·v with a common selected planar velocity.
#[derive(Debug)]
struct PlanarVector3 {
    /// Joint planar differential or an oriented direction with retained speed evidence.
    value: CurveVector2,
    /// Spatial image of the first planar basis vector.
    u: Vector3,
    /// Spatial image of the second planar basis vector.
    v: Vector3,
}

/// Unevaluated spatial derivative with two certified native projections at one parameter.
#[derive(Debug)]
struct NativeDerivative3 {
    /// Rational curve supplying the original controls and projection charts.
    curve: Curve3,
    /// Exact parameter shared by every coordinate projection.
    parameter: Parameter,
    /// Positive order requested by the spatial derivative query.
    order: usize,
    /// Composed affine image, of which only the linear part acts on the derivative.
    transform: Option<Matrix4>,
}

impl NativeDerivative3 {
    /// Compose the linear transport of a native derivative. Keep the
    /// temporary matrices off the recursive root-scaled vector path.
    #[inline(never)]
    fn transformed(&self, transform: &Matrix4) -> Self {
        Self {
            curve: self.curve.clone(),
            parameter: self.parameter.clone(),
            order: self.order,
            transform: Some(match &self.transform {
                Some(previous) => transform.clone() * previous.clone(),
                None => transform.clone(),
            }),
        }
    }
}

impl GeometricVector3 {
    /// Retains authored exact coordinates.
    pub fn from_coordinates(vector: Vector3) -> Self {
        Self {
            data: VectorData3::Represented(vector),
        }
    }

    /// Borrows represented coordinates without projecting selected values.
    pub fn try_coordinates(&self) -> Option<&Vector3> {
        match &self.data {
            VectorData3::Represented(v) => Some(v),
            _ => None,
        }
    }

    /// Borrow Cartesian scalars for a consumer that requires them, or report unsupported selected evaluation.
    pub(crate) fn require_coordinates(&self) -> GeometryResult<&Vector3> {
        self.try_coordinates()
            .ok_or(GeometryError::UnsupportedSelectedEvaluation)
    }

    /// Compares `direction dot self` with an authored exact value.
    /// A native derivative projects its original controls onto the query direction
    /// and differentiates at the retained parameter and order. After an
    /// affine map with linear part M, the query uses Mᵀ times the direction.
    /// Translation drops out. This projection has its own control, weight
    /// and knot arrays even when both coordinate projections are cached.
    /// Refusal of any of these arrays returns numeric exhaustion.
    /// A retained planar differential instead pulls this linear form back
    /// into its joint image.
    /// Radical parallel derivatives currently support only a zero RHS.
    pub fn compare_linear_form(&self, direction: &Vector3, rhs: &Real) -> GeometryResult<Ordering> {
        crate::context::strict(|| match &self.data {
            VectorData3::Represented(vector) => decided_order(compare_reals(
                &direction.dot(vector),
                rhs,
                crate::STRICT_PREDICATES,
            )),
            VectorData3::Planar(image) => Ok(image.value.compare_linear_form(
                &direction.dot(&image.u),
                &direction.dot(&image.v),
                rhs,
            )?),
            VectorData3::NativeDerivative(image) => {
                let pulled;
                let direction = if let Some(map) = &image.transform {
                    pulled = Vector3::new([
                        direction.dot(&map.transform_direction3(&Vector3::x())),
                        direction.dot(&map.transform_direction3(&Vector3::y())),
                        direction.dot(&map.transform_direction3(&Vector3::z())),
                    ]);
                    &pulled
                } else {
                    direction
                };
                let projected = image.curve.planar_control_image(|point| {
                    hypercurve::Point2::new(
                        direction.dot(&Vector3::from(point.clone())),
                        Real::zero(),
                    )
                })?;
                let mut derivatives =
                    projected.derivatives_at(&image.parameter.curve_parameter(), image.order)?;
                Ok(derivatives
                    .pop()
                    .expect("positive derivative order")
                    .compare_linear_form(&Real::one(), &Real::zero(), rhs)?)
            }
            VectorData3::Joint(_) | VectorData3::RootScaled(_) => self.linear_query(direction, rhs),
        })
    }

    /// Compares one coordinate without materializing an independent root.
    pub fn compare_coordinate(&self, axis: Axis, rhs: &Real) -> GeometryResult<Ordering> {
        let direction = match axis {
            Axis::X => Vector3::x(),
            Axis::Y => Vector3::y(),
            Axis::Z => Vector3::z(),
        };
        self.compare_linear_form(&direction, rhs)
    }

    /// Decides the sign of one exact coordinate.
    pub fn coordinate_sign(&self, axis: Axis) -> GeometryResult<RealSign> {
        Ok(match self.compare_coordinate(axis, &Real::zero())? {
            Ordering::Less => RealSign::Negative,
            Ordering::Equal => RealSign::Zero,
            Ordering::Greater => RealSign::Positive,
        })
    }

    /// Proves whether all three coordinates vanish.
    pub fn is_zero(&self) -> GeometryResult<bool> {
        for axis in [Axis::X, Axis::Y, Axis::Z] {
            if self.coordinate_sign(axis)? != RealSign::Zero {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Applies the linear part of an invertible affine transform.
    /// Translation has no effect on a vector. The source remains exact.
    /// A root-scaled vector keeps its original positive divisor. A general
    /// affine map can change its length even when the input has unit length.
    pub fn affine_image(&self, transform: &Matrix4) -> GeometryResult<Self> {
        crate::context::strict(|| {
            affine_transform_orientation(transform)?;
            match &self.data {
                VectorData3::Represented(v) => {
                    Ok(Self::from_coordinates(transform.transform_direction3(v)))
                }
                VectorData3::Planar(image) => Self::from_planar(
                    image.value.clone(),
                    transform.transform_direction3(&image.u),
                    transform.transform_direction3(&image.v),
                ),
                VectorData3::NativeDerivative(image) => Ok(Self {
                    data: VectorData3::NativeDerivative(share_geometry(
                        image.transformed(transform),
                    )?),
                }),
                VectorData3::Joint(image) => {
                    Self::from_forms(algebra::transform_forms(&image.coordinates, transform)?)
                }
                VectorData3::RootScaled(image) => Self::root_scaled(
                    image.source.affine_image(transform)?,
                    image.divisor_squared.try_clone()?,
                ),
            }
        })
    }

    /// Lift stored components immediately. A selected differential needs
    /// storage for the common planar source and its two basis vectors.
    pub(super) fn from_planar(value: CurveVector2, u: Vector3, v: Vector3) -> GeometryResult<Self> {
        if let Some((x, y)) = value.represented_coordinates() {
            return Ok(Self::from_coordinates(u * x + v * y));
        }
        Ok(Self {
            data: VectorData3::Planar(share_geometry(PlanarVector3 { value, u, v })?),
        })
    }

    /// Reserve one definition for all three forms, preserving their joint dependencies.
    pub(super) fn from_forms(coordinates: [CurvePointRationalForm2; 3]) -> GeometryResult<Self> {
        Ok(Self {
            data: VectorData3::Joint(share_geometry(JointVector3 { coordinates })?),
        })
    }

    /// Retain the numerator and its proved positive squared divisor together.
    /// A refused allocation releases both without publishing a quotient.
    fn root_scaled(source: Self, divisor_squared: PositiveForm) -> GeometryResult<Self> {
        Ok(Self {
            data: VectorData3::RootScaled(share_geometry(RootScaledVector3 {
                source,
                divisor_squared,
            })?),
        })
    }

    /// For a positive order, check derivative table size and evaluate both native projections
    /// at the same parameter before returning a reusable spatial derivative recipe.
    pub(super) fn native_derivative(
        curve: &Curve3,
        parameter: &Parameter,
        order: usize,
    ) -> GeometryResult<Self> {
        // Prove both projections evaluable before publishing a vector. This
        // retains one source parameter; projections are not new coordinate roots.
        if order
            .checked_add(1)
            .filter(|n| *n <= isize::MAX as usize / std::mem::size_of::<CurveVector2>())
            .is_none()
        {
            return Err(GeometryError::Numeric(hyperreal::Problem::OutOfRange));
        }
        for axis in [Axis::X, Axis::Z] {
            curve
                .projection(axis)?
                .derivatives_at(&parameter.curve_parameter(), order)?;
        }
        Ok(Self {
            data: VectorData3::NativeDerivative(share_geometry(NativeDerivative3 {
                curve: curve.clone(),
                parameter: parameter.clone(),
                order,
                transform: None,
            })?),
        })
    }
}
