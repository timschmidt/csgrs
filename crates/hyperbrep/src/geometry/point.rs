//! Spatial points with exact coordinates or retained curve and surface images.
//! Comparisons and bounds use the original parameter or joint UV selection.

#[path = "point_queries.rs"]
mod queries;

use std::borrow::Cow;
use std::cmp::Ordering;
use std::sync::OnceLock;
use triomphe::Arc;

use hypercurve::{Axis2, Curve2, CurvePoint2, CurvePointAffineForm2, Point2, RationalBezier2};
use hyperlimit::{PredicateOutcome, compare_reals, point3_equal};

use super::surface_point::RationalSurfacePoint;
use super::tensor;
use super::{
    Curve3, CurveGeometry3, Surface, SurfaceGeometry, TransformMetric, affine_transform_orientation,
};
use crate::reservation::share_geometry;
use crate::{Aabb, GeometryError, GeometryResult, Matrix4, Parameter, Point3, Real, Vector3};

/// Model-space coordinate axis. Copying, equality and hashing use
/// the axis label independently of any particular point or frame.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum Axis {
    /// Model-space x axis.
    X,
    /// Model-space y axis.
    Y,
    /// Model-space z axis.
    Z,
}

/// An exact spatial point with authored coordinates or retained image evidence.
///
/// A selected curve image keeps its immutable source and parameter. It remains
/// meaningful when no independent [`Real`] coordinates are stored. Exact
/// predicates reuse this evidence. Bounds serve only as enclosures.
/// The source geometry owns no reference back to this point or its model.
/// Surface images retain the joint UV and source surface. At a known longitude,
/// cylinder height and cone slant distance enter the image affinely.
/// A clone shares retained evidence and its projection caches. Debug
/// formatting exposes that state and can change after a query. Use
/// [coincidence](Self::coincides_with) to compare geometric positions.
///
/// For a selected native line, rational Bézier or NURBS, coordinate
/// queries prepare the xy or xz control image on demand. Each successful
/// image is shared across points on that curve. A failed build leaves
/// that projection available for retry. Refusal of the shared image,
/// projection cache or local control, weight or knot arrays returns
/// `GeometryError::Numeric(Problem::Exhausted)`. Scalar operations
/// and the planar evaluator have separate storage requirements.
#[derive(Clone, Debug)]
pub struct GeometricPoint3 {
    /// Authoritative coordinates or the source and selector from which to recover them.
    data: PointData3,
}

/// Evidence available to strict point queries and native replay.
#[derive(Clone, Debug)]
enum PointData3 {
    /// Three stored exact scalar coordinates.
    Authored(
        /// Model-space position supplied or evaluated as scalars.
        Point3,
    ),
    /// A curve evaluated at an exact parameter in its authored chart.
    CurveImage(
        /// Shared curve, parameter and projected evaluation evidence.
        Arc<CurvePointImage3>,
    ),
    /// A plane evaluated directly through its affine frame.
    PlaneImage(
        /// Shared plane and joint UV selection.
        Arc<SurfacePointImage3<()>>,
    ),
    /// A tensor, profile extrusion or fixed-angle cylinder or cone ruling
    /// evaluated in one selected chart.
    RationalImage(
        /// Shared surface, UV selection and checked homogeneous maps.
        Arc<SurfacePointImage3<RationalSurfacePoint>>,
    ),
}

/// A selected UV and its source survive together across clones of the spatial point.
#[derive(Debug)]
struct SurfacePointImage3<T> {
    /// Immutable surface whose chart contains the UV selection.
    surface: Surface,
    /// Joint parameter point, including any relations between its two coordinates.
    parameter: CurvePoint2,
    /// Homogeneous maps stored alongside the selection. A plane needs no extra data.
    rational: T,
}

impl<T> SurfacePointImage3<T> {
    /// Rebuild image evidence on the transformed carrier. Cylinder height
    /// and cone slant distance scale with the unit ruling. Reflection negates the
    /// angular coordinate to preserve the right-handed frame.
    fn transformed(&self, transform: &Matrix4, reflected: bool) -> GeometryResult<GeometricPoint3> {
        let metric = TransformMetric::new(transform);
        if matches!(
            self.surface.data.geometry,
            SurfaceGeometry::Cylinder(_) | SurfaceGeometry::Cone(_)
        ) {
            let surface = self.surface.transformed(&metric, reflected)?;
            let scale = metric.scale()?;
            if !reflected && scale == &Real::one() {
                return surface.point_at(&self.parameter);
            }
            // Project v in its original field before applying the
            // scale. This keeps the angle represented even when v
            // comes from a dependent polynomial fiber.
            let angle = super::surface_point::ruling_angle(&self.parameter)?;
            let distance = self
                .parameter
                .affine_form(Real::zero(), Real::one(), Real::zero())
                .parameter()?;
            let uv = distance.affine_point(
                Real::zero(),
                if reflected { -angle } else { angle },
                scale.clone(),
                Real::zero(),
            )?;
            return surface.point_at(&uv);
        }
        self.surface
            .transformed(&metric, false)?
            .point_at(&self.parameter)
    }
}

/// Borrow a retained planar point and its affine embedding into model space.
struct PlanarPointView<'a> {
    /// UV evidence for a surface point or planar curve image.
    point: &'a CurvePoint2,
    /// Position corresponding to UV = (0, 0).
    origin: &'a Point3,
    /// Spatial displacement for a unit increase in the first chart coordinate.
    u: &'a Vector3,
    /// Spatial displacement for a unit increase in the second chart coordinate.
    v: &'a Vector3,
}

impl PlanarPointView<'_> {
    /// Evaluate the affine frame at a represented UV, including enclosure corners.
    fn lift(&self, point: &Point2) -> Point3 {
        self.origin.clone() + self.u.clone() * point.x() + self.v.clone() * point.y()
    }
}

/// A curve evaluation kept in its source parameterization for subsequent exact queries.
#[derive(Debug)]
struct CurvePointImage3 {
    /// Immutable spatial carrier, including its active domain and traversal.
    curve: Curve3,
    /// Evaluation parameter on the spatial curve before any mapping into a planar source.
    parameter: Parameter,
    /// Selected planar evidence used to compare coordinates and bound the spatial point.
    projections: PointProjections3,
}

/// Lazily constructed planar curves shared by all selected evaluations of a native spatial curve.
#[derive(Debug, Default)]
pub(super) struct CurveProjections3 {
    /// Control image in (x, y), with the original weights and chart.
    xy: OnceLock<Curve2>,
    /// Control image in (x, z), prepared when a z query needs it.
    xz: OnceLock<Curve2>,
}

/// Planar point evidence retained by a single spatial evaluation.
#[derive(Debug)]
enum PointProjections3 {
    /// Cache successful evaluations of the native curve's coordinate projections.
    Native {
        /// Selected point on the (x, y) projection.
        xy: OnceLock<CurvePoint2>,
        /// Selected point on the (x, z) projection.
        xz: OnceLock<CurvePoint2>,
    },
    /// A planar source evaluated in its original frame and parameterization.
    Planar(
        /// Joint UV retained for subsequent affine forms.
        CurvePoint2,
    ),
}

impl Default for PointProjections3 {
    /// Start both native point projections cold so each axis can be queried independently.
    fn default() -> Self {
        Self::Native {
            xy: OnceLock::new(),
            xz: OnceLock::new(),
        }
    }
}

impl GeometricPoint3 {
    /// Retains authored exact coordinates without conversion.
    pub fn from_coordinates(point: Point3) -> Self {
        Self {
            data: PointData3::Authored(point),
        }
    }

    /// Borrows stored scalar coordinates without reconstructing a selected image.
    ///
    /// `None` is an unavailable view, not an invalid or approximate point.
    pub fn try_coordinates(&self) -> Option<&Point3> {
        match &self.data {
            PointData3::Authored(point) => Some(point),
            PointData3::CurveImage(_)
            | PointData3::PlaneImage(_)
            | PointData3::RationalImage(_) => None,
        }
    }

    /// Borrows the retained source curve and its authored parameter, if present.
    pub fn curve_source(&self) -> Option<(&Curve3, &Parameter)> {
        match &self.data {
            PointData3::Authored(_) | PointData3::PlaneImage(_) | PointData3::RationalImage(_) => {
                None
            }
            PointData3::CurveImage(image) => Some((&image.curve, &image.parameter)),
        }
    }

    /// Borrows the retained surface and joint UV point, when present.
    ///
    /// The UV point keeps its shared source and selector. This view does not
    /// promise independent UV or spatial scalar coordinates.
    pub fn surface_source(&self) -> Option<(&Surface, &CurvePoint2)> {
        match &self.data {
            PointData3::PlaneImage(image) => Some((&image.surface, &image.parameter)),
            PointData3::RationalImage(image) => Some((&image.surface, &image.parameter)),
            _ => None,
        }
    }

    /// Retain a domain-checked UV and its surface in one allocation. Check the
    /// original weight before retaining a rational image. A plane uses its frame.
    pub(super) fn from_surface_image(
        surface: &Surface,
        parameter: &CurvePoint2,
    ) -> GeometryResult<Self> {
        let data = match &surface.data.geometry {
            SurfaceGeometry::Plane(_) => {
                PointData3::PlaneImage(share_geometry(SurfacePointImage3 {
                    surface: surface.clone(),
                    parameter: parameter.clone(),
                    rational: (),
                })?)
            }
            SurfaceGeometry::Cylinder(_)
            | SurfaceGeometry::Cone(_)
            | SurfaceGeometry::RationalBezier(_)
            | SurfaceGeometry::Nurbs(_)
            | SurfaceGeometry::Extrusion(_) => {
                let rational = RationalSurfacePoint::new(surface, parameter)?;
                PointData3::RationalImage(share_geometry(SurfacePointImage3 {
                    surface: surface.clone(),
                    parameter: parameter.clone(),
                    rational,
                })?)
            }
            _ => return Err(GeometryError::UnsupportedSelectedEvaluation),
        };
        Ok(Self { data })
    }

    /// Certifies whether two spatial points coincide, under strict predicates.
    ///
    /// Shared source and parameter evidence proves equality directly. Different
    /// parameters may still denote the same point on a self-intersecting curve.
    /// Independent images compare through their retained coordinate evidence;
    /// overlapping enclosures alone never prove coincidence. An undecided
    /// comparison may be settled by another coordinate. An invalid operation
    /// or exhausted proof returns its original error before further projections.
    pub fn coincides_with(&self, other: &Self) -> GeometryResult<bool> {
        crate::context::strict(|| {
            if let (Some(first), Some(second)) = (self.try_coordinates(), other.try_coordinates()) {
                return match point3_equal(first, second, crate::STRICT_PREDICATES) {
                    PredicateOutcome::Decided { value, .. } => Ok(value),
                    PredicateOutcome::Unknown { needed, stage } => {
                        Err(GeometryError::PredicateUnresolved { needed, stage })
                    }
                };
            }
            let optional_order = |result: GeometryResult<Ordering>| match result {
                Ok(order) => Ok(Some(order)),
                Err(error) if error.allows_alternative_proof() => Ok(None),
                Err(error) => Err(error),
            };
            if let (PointData3::CurveImage(first), PointData3::CurveImage(second)) =
                (&self.data, &other.data)
                && (Arc::ptr_eq(first, second)
                    || (first.curve.shares_identity(&second.curve)
                        && optional_order(first.parameter.compare(&second.parameter))?
                            == Some(Ordering::Equal)))
            {
                return Ok(true);
            }
            match (&self.data, &other.data) {
                (PointData3::PlaneImage(a), PointData3::PlaneImage(b)) if Arc::ptr_eq(a, b) => {
                    return Ok(true);
                }
                (PointData3::RationalImage(a), PointData3::RationalImage(b))
                    if Arc::ptr_eq(a, b) =>
                {
                    return Ok(true);
                }
                _ => {}
            }
            // Distinct points almost always differ along a generic direction,
            // which refinement separates cheaply; proving a shared coordinate
            // exactly equal first can cost far more. A decided difference
            // proves distinctness; equality or no decision falls through.
            if let (Some((first, first_uv)), Some((second, second_uv))) = (
                self.rational_surface_source(),
                other.rational_surface_source(),
            ) {
                let direction = Vector3::new([
                    Real::one(),
                    (Real::one() / Real::from(3)).map_err(GeometryError::Numeric)?,
                    (Real::one() / Real::from(7)).map_err(GeometryError::Numeric)?,
                ]);
                let order = first.linear_form(first_uv, &direction).and_then(|a| {
                    let b = second.linear_form(second_uv, &direction)?;
                    Ok(a.compare(&b)?)
                });
                if matches!(
                    optional_order(order)?,
                    Some(Ordering::Less | Ordering::Greater)
                ) {
                    return Ok(false);
                }
            }
            super::any_proved([Axis::X, Axis::Y, Axis::Z].into_iter().map(|axis| {
                self.compare_coordinate(other, axis)
                    .map(|order| !order.is_eq())
            }))
            .map(|distinct| !distinct)
        })
    }

    /// Certifies the order of one coordinate without materializing a selected point.
    /// A rational surface image supplies its numerator and weight in the
    /// same UV chart. An affine coordinate compared against it has unit
    /// denominator. A refused local coefficient table returns numeric exhaustion.
    pub fn compare_coordinate(&self, other: &Self, axis: Axis) -> GeometryResult<Ordering> {
        crate::context::strict(|| {
            if let (Some(first), Some(second)) = (self.try_coordinates(), other.try_coordinates()) {
                return match compare_reals(
                    coordinate(first, axis),
                    coordinate(second, axis),
                    crate::STRICT_PREDICATES,
                ) {
                    PredicateOutcome::Decided { value, .. } => Ok(value),
                    PredicateOutcome::Unknown { needed, stage } => {
                        Err(GeometryError::PredicateUnresolved { needed, stage })
                    }
                };
            }
            if self.rational_surface_source().is_some() || other.rational_surface_source().is_some()
            {
                return Ok(self
                    .rational_coordinate(axis)?
                    .compare(&other.rational_coordinate(axis)?)?);
            }
            if self.planar_source().is_some() || other.planar_source().is_some() {
                return Ok(self
                    .affine_coordinate(axis)?
                    .compare(&other.affine_coordinate(axis)?)?);
            }
            let projection_axis = if axis == Axis::X { Axis2::X } else { Axis2::Y };
            Ok(self
                .projection(axis)?
                .compare_coordinate(other.projection(axis)?.as_ref(), projection_axis)?)
        })
    }

    /// Compares `direction · self` with `rhs` under strict predicates.
    ///
    /// A selected image evaluates the linear form through its source controls
    /// or retained planar frame and reuses its selected parameter. This proves
    /// plane membership and sides without constructing independent
    /// scalar coordinates. For a rational surface image the projection
    /// combines all three numerators before division by the original
    /// weight. A native curve projects its controls onto the requested
    /// direction independently of the cached coordinate projections.
    /// A refused local grid or projection array returns numeric exhaustion.
    /// Unresolved proof work returns a typed error.
    pub fn compare_linear_form(&self, direction: &Vector3, rhs: &Real) -> GeometryResult<Ordering> {
        crate::context::strict(|| {
            if let Some((image, uv)) = self.rational_surface_source() {
                return Ok(image.linear_form(uv, direction)?.compare_to_real(rhs)?);
            }
            if let Some(frame) = self.planar_source() {
                return Ok(frame
                    .point
                    .affine_form(
                        direction.dot(frame.u),
                        direction.dot(frame.v),
                        direction.dot(&Vector3::from(frame.origin.clone())),
                    )
                    .compare_to_real(rhs)?);
            }
            match &self.data {
                PointData3::Authored(point) => super::decided_order(compare_reals(
                    &direction.dot(&Vector3::from(point.clone())),
                    rhs,
                    crate::STRICT_PREDICATES,
                )),
                PointData3::CurveImage(image) => {
                    let curve = image.curve.planar_control_image(|point| {
                        Point2::new(direction.dot(&Vector3::from(point.clone())), Real::zero())
                    })?;
                    let point = curve.point_at(image.parameter.curve_parameter())?;
                    Ok(point.compare_coordinate(
                        &Point2::new(rhs.clone(), Real::zero()).into(),
                        Axis2::X,
                    )?)
                }
                PointData3::PlaneImage(_) | PointData3::RationalImage(_) => {
                    Err(GeometryError::UnsupportedSelectedEvaluation)
                }
            }
        })
    }

    /// Returns a conservative exact enclosure, which may have nonzero extent.
    ///
    /// This does not promise a requested width or replace retained point evidence
    /// with a representative coordinate. A rational image needs all
    /// three coordinate bounds. A failed copy or certificate leaves the
    /// original point available for retry.
    pub fn bounds(&self) -> GeometryResult<Aabb> {
        crate::context::strict(|| {
            if let Some(point) = self.try_coordinates() {
                return Ok(Aabb::new(point.clone(), point.clone()));
            }
            if self.rational_surface_source().is_some() {
                let (x0, x1) = self.rational_coordinate(Axis::X)?.bounds()?;
                let (y0, y1) = self.rational_coordinate(Axis::Y)?.bounds()?;
                let (z0, z1) = self.rational_coordinate(Axis::Z)?.bounds()?;
                return Ok(Aabb::new(Point3::new(x0, y0, z0), Point3::new(x1, y1, z1)));
            }
            if let Some(frame) = self.planar_source() {
                let bounds = frame.point.bounds()?;
                return super::exact_point_bounds(&[
                    frame.lift(&Point2::new(bounds.min_x().clone(), bounds.min_y().clone())),
                    frame.lift(&Point2::new(bounds.min_x().clone(), bounds.max_y().clone())),
                    frame.lift(&Point2::new(bounds.max_x().clone(), bounds.min_y().clone())),
                    frame.lift(&Point2::new(bounds.max_x().clone(), bounds.max_y().clone())),
                ]);
            }
            let xy = self.projection(Axis::X)?.bounds()?;
            let xz = self.projection(Axis::Z)?.bounds()?;
            Ok(Aabb::new(
                Point3::new(xy.min_x().clone(), xy.min_y().clone(), xz.min_y().clone()),
                Point3::new(xy.max_x().clone(), xy.max_y().clone(), xz.max_y().clone()),
            ))
        })
    }

    /// Apply an invertible affine transform admitted by the retained source.
    /// Selected cylinder and cone rulings require a similarity. The distance
    /// scales with the frame and a reflection reverses the unwrapped angle.
    /// Re-evaluation can fail to reserve the transformed image or its source.
    pub fn transformed(&self, transform: &Matrix4) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let reflected = affine_transform_orientation(transform)? == Ordering::Less;
            match &self.data {
                PointData3::Authored(point) => Ok(Self::from_coordinates(
                    transform
                        .transform_point3(point)
                        .map_err(GeometryError::Numeric)?,
                )),
                PointData3::CurveImage(image) => image
                    .curve
                    .transformed(transform)?
                    .point_at(&image.parameter),
                PointData3::PlaneImage(image) => image.transformed(transform, reflected),
                PointData3::RationalImage(image) => image.transformed(transform, reflected),
            }
        })
    }

    /// Borrow a plane frame for a surface point or a point evaluated on a planar curve image.
    fn planar_source(&self) -> Option<PlanarPointView<'_>> {
        match &self.data {
            PointData3::PlaneImage(image) => {
                let SurfaceGeometry::Plane(frame) = &image.surface.data.geometry else {
                    return None;
                };
                Some(PlanarPointView {
                    point: &image.parameter,
                    origin: &frame.origin,
                    u: &frame.u,
                    v: &frame.v,
                })
            }
            PointData3::CurveImage(image) => {
                let (CurveGeometry3::PlanarImage(frame), PointProjections3::Planar(point)) =
                    (&image.curve.data.geometry, &image.projections)
                else {
                    return None;
                };
                Some(PlanarPointView {
                    point,
                    origin: &frame.origin,
                    u: &frame.u,
                    v: &frame.v,
                })
            }
            PointData3::Authored(_) | PointData3::RationalImage(_) => None,
        }
    }

    /// Borrow the prepared rational fields and their joint UV selection when available.
    fn rational_surface_source(&self) -> Option<(&RationalSurfacePoint, &CurvePoint2)> {
        let PointData3::RationalImage(image) = &self.data else {
            return None;
        };
        Some((&image.rational, &image.parameter))
    }

    /// Express a spatial coordinate over the surface weight, or over one for an affine coordinate.
    fn rational_coordinate(
        &self,
        axis: Axis,
    ) -> GeometryResult<hypercurve::CurvePointRationalForm2> {
        if let Some((image, uv)) = self.rational_surface_source() {
            let index = match axis {
                Axis::X => 0,
                Axis::Y => 1,
                Axis::Z => 2,
            };
            return image.coordinate(uv, index);
        }
        let affine = self.affine_coordinate(axis)?;
        let [a, b, c] = affine.coefficients();
        Ok(affine.source().rational_form(
            tensor::affine_pullback(c.clone(), a.clone(), b.clone())?,
            tensor::constant_pullback(Real::one())?,
        )?)
    }

    /// Pull a coordinate back through the plane frame or select it from the native coordinate projection.
    fn affine_coordinate(&self, axis: Axis) -> GeometryResult<CurvePointAffineForm2> {
        if let Some(frame) = self.planar_source() {
            let index = match axis {
                Axis::X => 0,
                Axis::Y => 1,
                Axis::Z => 2,
            };
            return Ok(frame.point.affine_form(
                frame.u[index].clone(),
                frame.v[index].clone(),
                coordinate(frame.origin, axis).clone(),
            ));
        }
        let (a, b) = if axis == Axis::X {
            (Real::one(), Real::zero())
        } else {
            (Real::zero(), Real::one())
        };
        Ok(self.projection(axis)?.affine_form(a, b, Real::zero()))
    }

    /// Build an owned pair for authored coordinates. For a native curve
    /// image borrow the cached XY or XZ point, evaluating it on first use.
    /// Failed evaluations remain retryable. Surface and planar images use
    /// their own coordinate predicates and cannot use these caches.
    fn projection(&self, axis: Axis) -> GeometryResult<Cow<'_, CurvePoint2>> {
        match &self.data {
            PointData3::PlaneImage(_) | PointData3::RationalImage(_) => {
                Err(GeometryError::UnsupportedSelectedEvaluation)
            }
            PointData3::Authored(point) => Ok(Cow::Owned(
                Point2::new(
                    point.x.clone(),
                    if axis == Axis::Z {
                        point.z.clone()
                    } else {
                        point.y.clone()
                    },
                )
                .into(),
            )),
            PointData3::CurveImage(image) => {
                let PointProjections3::Native { xy, xz } = &image.projections else {
                    return Err(GeometryError::UnsupportedSelectedEvaluation);
                };
                let cache = if axis == Axis::Z { xz } else { xy };
                crate::cache::get_or_try_init(cache, || {
                    Ok(image
                        .curve
                        .projection(axis)?
                        .point_at(image.parameter.curve_parameter())?)
                })
                .map(Cow::Borrowed)
            }
        }
    }
}

/// Borrow a represented spatial coordinate for a strict scalar comparison.
fn coordinate(point: &Point3, axis: Axis) -> &Real {
    match axis {
        Axis::X => &point.x,
        Axis::Y => &point.y,
        Axis::Z => &point.z,
    }
}

impl From<Point3> for GeometricPoint3 {
    /// Take ownership of the three represented model-space coordinates.
    fn from(point: Point3) -> Self {
        Self::from_coordinates(point)
    }
}

impl Curve3 {
    /// Evaluates an exact point while retaining a selected parameter's evidence.
    ///
    /// Authored scalar parameters expose stored coordinates when that view is
    /// available. Retained translations and rotations instead preserve their
    /// origin's source through an exact affine image. Lines, rational Béziers,
    /// finite NURBS and planar images also
    /// accept selected algebraic parameters without materialization. A planar
    /// image retains its source point and evaluates frame linear forms through
    /// Hypercurve. Conics keep their exact angular semantics and currently
    /// require a scalar parameter view.
    ///
    /// Represented Bézier endpoints bypass the weighted row. Interior
    /// Bézier and represented NURBS queries can return numeric exhaustion
    /// for control or scratch storage. The same error applies if a selected
    /// image cannot be retained. A failed cold build can be retried.
    /// These reservations do not cover nested scalar allocations.
    ///
    /// ```
    /// use hyperbrep::{Curve3, Parameter, Point3, Real};
    /// let end = Point3::new(Real::from(2), Real::from(4), Real::from(6));
    /// let curve = Curve3::line(Point3::origin(), end.clone())?;
    /// let point = curve.point_at(&Parameter::from(Real::one()))?;
    /// assert_eq!(point.try_coordinates(), Some(&end));
    /// # Ok::<(), hyperbrep::GeometryError>(())
    /// ```
    pub fn point_at(&self, parameter: &Parameter) -> GeometryResult<GeometricPoint3> {
        if let CurveGeometry3::AffineImage(image) = &self.data.geometry {
            return crate::context::strict(|| image.point_at(parameter));
        }
        if let CurveGeometry3::Rotation(rotation) = &self.data.geometry {
            return crate::context::strict(|| {
                if !self.domain().contains(parameter)? {
                    return Err(GeometryError::ParameterOutsideDomain);
                }
                rotation.point_at(
                    parameter
                        .try_real()
                        .ok_or(GeometryError::UnsupportedSelectedEvaluation)?,
                )
            });
        }
        if let CurveGeometry3::Translation(line) = &self.data.geometry {
            return crate::context::strict(|| {
                if !self.domain().contains(parameter)? {
                    return Err(GeometryError::ParameterOutsideDomain);
                }
                line.point_at(
                    parameter
                        .try_real()
                        .ok_or(GeometryError::UnsupportedSelectedEvaluation)?,
                )
            });
        }
        if let CurveGeometry3::TensorImage(image) = &self.data.geometry {
            return crate::context::strict(|| {
                if !self.domain().contains(parameter)? {
                    return Err(GeometryError::ParameterOutsideDomain);
                }
                image.geometric_point_at(parameter)
            });
        }
        if let Some(value) = parameter.try_real()
            && !matches!(self.data.geometry, CurveGeometry3::PlanarImage(_))
        {
            return self
                .evaluate_real(value)
                .map(GeometricPoint3::from_coordinates);
        }
        crate::context::strict(|| {
            if !self.domain().contains(parameter)? {
                return Err(GeometryError::ParameterOutsideDomain);
            }
            if matches!(
                self.data.geometry,
                CurveGeometry3::CircleArc(_) | CurveGeometry3::EllipseArc(_)
            ) {
                return Err(GeometryError::UnsupportedSelectedEvaluation);
            }
            let projections = if let CurveGeometry3::PlanarImage(image) = &self.data.geometry {
                let mapped = parameter.affine_image(&image.source_scale, &image.source_offset)?;
                if let Some(value) = mapped.try_real() {
                    // Preserve the represented evaluator fast path where its
                    // owner provides coordinates; a retained point is equally valid.
                    match super::represented_curve_point(&image.source, value) {
                        Ok(point) => {
                            return Ok(GeometricPoint3::from_coordinates(image.lift(&point)));
                        }
                        Err(GeometryError::UnsupportedPcurveContour) => {}
                        Err(error) => return Err(error),
                    }
                }
                PointProjections3::Planar(image.source.point_at(mapped.curve_parameter())?)
            } else {
                PointProjections3::default()
            };
            Ok(GeometricPoint3 {
                data: PointData3::CurveImage(share_geometry(CurvePointImage3 {
                    curve: self.clone(),
                    parameter: parameter.clone(),
                    projections,
                })?),
            })
        })
    }

    /// Prepare the native curve’s parameter-preserving (x, y) or (x, z)
    /// control image on demand. X and Y share the first cache. Only a
    /// validated curve is published. A competing success may satisfy a
    /// reader whose own attempt failed. A refused cache allocation leaves
    /// both axes available for retry.
    pub(super) fn projection(&self, axis: Axis) -> GeometryResult<&Curve2> {
        let projections = crate::cache::get_or_try_init(&self.data.projections, || {
            share_geometry(CurveProjections3::default())
        })?;
        let cache = if axis == Axis::Z {
            &projections.xz
        } else {
            &projections.xy
        };
        crate::cache::get_or_try_init(cache, || {
            let second_axis = if axis == Axis::Z { 2 } else { 1 };
            self.planar_control_image(|point| {
                Point2::new(
                    point.x.clone(),
                    super::control_coordinate(point, second_axis).clone(),
                )
            })
        })
    }

    /// Lift an affine map of the native controls into the original
    /// parameter chart. Keep a line as a degree-one rational Bézier so
    /// a constant projection is valid. Preserve positive weights, spline
    /// degree and every knot. Refused arrays and planar validation errors
    /// propagate before returning a curve. Other carriers need their own
    /// evaluation rules.
    pub(super) fn planar_control_image(
        &self,
        point: impl Fn(&Point3) -> Point2,
    ) -> GeometryResult<Curve2> {
        use crate::reservation::geometry_table;
        if let CurveGeometry3::Line(line) = &self.data.geometry {
            let controls = geometry_table([&line.start, &line.end].into_iter().map(point))?;
            let weights = geometry_table(std::iter::repeat_n(Real::one(), 2))?;
            return Ok(Curve2::try_from(RationalBezier2::try_new(
                controls, weights,
            )?)?);
        }
        let net = super::rational_net(self).ok_or(GeometryError::UnsupportedSelectedEvaluation)?;
        net.image(geometry_table(net.controls.iter().map(point))?)
    }
}

/// Check ownership and lazy projection lifetime after the caller drops its source handle.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::tests::exhausted;
    use std::sync::Arc;

    /// Two polynomial descriptions of the same parameter require a comparison before any image projection.
    #[test]
    fn shared_curve_parameter_refusal_precedes_image_projection() {
        // P(t) = t⁵ + t − 1 is strictly increasing on [0,1].
        // Multiplication by (1+t) preserves its unique root there.
        let root = |coefficients: &[i32]| {
            let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
                coefficients.iter().copied().map(Real::from).collect(),
            )
            .unwrap()
            .isolate_unit_interval_roots()
            .unwrap();
            assert_eq!(roots.len(), 1);
            Parameter::from(roots[0].clone())
        };
        let line =
            Curve3::line(Point3::origin(), Point3::new(1.into(), 2.into(), 3.into())).unwrap();
        let a = root(&[-1, 1, 0, 0, 0, 1]);
        let b = root(&[-1, 0, 1, 0, 0, 1, 1]);
        let first = line.point_at(&a).unwrap();
        let second = line.point_at(&b).unwrap();
        let budget = crate::OperationContext::strict(crate::WorkBudget::ZERO);
        let mut reference = None;
        let denied = budget.evaluate(|| reference = Some(a.compare(&b)));
        assert!(denied.result.is_err(), "{reference:?}");
        let mut observed = None;
        let result = budget.evaluate(|| observed = Some(first.coincides_with(&second)));
        assert_eq!(result.result, denied.result);
        assert_eq!(
            observed.unwrap().unwrap_err(),
            reference.unwrap().unwrap_err()
        );
        assert!(line.data.projections.get().is_none());
        assert!(first.coincides_with(&second).unwrap());
    }

    /// Stop at a refused x comparison before preparing the z projection, then retry on the same points.
    #[test]
    fn coordinate_refusal_leaves_later_projections_cold() {
        let source = Curve3::rational_bezier(
            [-5, -7, -9, -11, -13, 145]
                .map(|n| Point3::new((Real::from(n) / Real::from(5)).unwrap(), 0.into(), 0.into()))
                .to_vec(),
            vec![Real::one(); 6],
        )
        .unwrap();
        let selected = |y| {
            let crate::CurveParameterLocation::Parameters(roots) =
                source.parameters_of(Point3::origin()).unwrap()
            else {
                panic!("expected quintic root")
            };
            let line = Curve3::line(
                Point3::new(0.into(), Real::from(y), 0.into()),
                Point3::new(1.into(), Real::from(y), 1.into()),
            )
            .unwrap();
            let point = line.point_at(&roots[0]).unwrap();
            (line, point)
        };
        let (line, first) = selected(0);
        let (_, second) = selected(1);
        let mut observed = None;
        let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
            .evaluate(|| observed = Some(first.coincides_with(&second)));
        assert_eq!(
            denied.result.unwrap_err().kind(),
            crate::WorkKind::RootRefinement
        );
        assert!(
            matches!(observed.unwrap(), Err(GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(blocker))) if blocker.reason() == hypercurve::UncertaintyReason::BudgetExhausted)
        );
        let projections = line.data.projections.get().unwrap();
        assert!(projections.xy.get().is_some());
        assert!(projections.xz.get().is_none());
        assert!(!first.coincides_with(&second).unwrap());
        let Cow::Borrowed(xy) = first.projection(Axis::X).unwrap() else {
            panic!("a selected curve image must borrow its cached projection")
        };
        let alias = first.clone();
        assert!(std::ptr::eq(
            xy,
            alias.projection(Axis::Y).unwrap().as_ref()
        ));
        assert!(projections.xz.get().is_none());
    }

    /// Select the unique unit-interval root of 2t³ − 1 by incidence.
    fn cubic_parameter() -> Parameter {
        let curve = Curve3::rational_bezier(
            [-1, -1, -1, 1]
                .map(|x| Point3::new(x.into(), 0.into(), 0.into()))
                .to_vec(),
            vec![Real::one(); 4],
        )
        .unwrap();
        let crate::CurveParameterLocation::Parameters(parameters) =
            curve.parameters_of(Point3::origin()).unwrap()
        else {
            panic!("selected root");
        };
        assert_eq!(parameters.len(), 1);
        assert!(parameters[0].try_real().is_none());
        parameters.into_iter().next().unwrap()
    }

    /// Refuse a cone ruling before publication. At longitude zero and
    /// semi-angle π/4, x = z > 0 for the positive selected slant distance.
    #[test]
    fn selected_cone_ruling_storage_retry() {
        let uv = cubic_parameter()
            .curve_parameter()
            .affine_point(0.into(), 0.into(), 1.into(), 0.into())
            .unwrap();
        let cone = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            (Real::pi() / Real::from(4)).unwrap(),
        )
        .unwrap();
        let image = || cone.point_at(&uv);
        exhausted::<Real, _>(0, image);
        exhausted::<Vec<Real>, _>(0, image);
        exhausted::<SurfacePointImage3<RationalSurfacePoint>, _>(0, image);
        let point = image().unwrap();
        assert_eq!(point.surface_source().unwrap().1, &uv);
        assert_eq!(
            point.compare_linear_form(&(Vector3::x() - Vector3::z()), &0.into()),
            Ok(Ordering::Equal)
        );
        assert_eq!(
            point.compare_linear_form(&Vector3::z(), &0.into()),
            Ok(Ordering::Greater)
        );
        assert!(matches!(
            point.transformed(&Matrix4::affine_nonuniform_scale([
                1.into(),
                1.into(),
                2.into()
            ])),
            Err(GeometryError::UnsupportedTransform)
        ));
        assert!(
            point
                .coincides_with(&point.transformed(&Matrix4::identity()).unwrap())
                .unwrap()
        );
    }

    /// Retry a cylinder ruling after each storage refusal and a rejected
    /// distortion. A nearby axial translation must still be distinct.
    #[test]
    fn selected_cylinder_ruling_storage_retry() {
        let height = cubic_parameter()
            .curve_parameter()
            .affine_point(0.into(), 0.into(), 1.into(), 0.into())
            .unwrap();
        let cylinder = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            3.into(),
        )
        .unwrap();
        exhausted::<Real, _>(0, || cylinder.point_at(&height));
        exhausted::<Vec<Real>, _>(0, || cylinder.point_at(&height));
        exhausted::<SurfacePointImage3<RationalSurfacePoint>, _>(0, || cylinder.point_at(&height));
        let point = cylinder.point_at(&height).unwrap();
        assert_eq!(point.surface_source().unwrap().1, &height);
        assert_eq!(
            point.compare_linear_form(&Vector3::x(), &3.into()).unwrap(),
            Ordering::Equal
        );
        assert!(matches!(
            point.transformed(&Matrix4::affine_nonuniform_scale([
                1.into(),
                1.into(),
                2.into()
            ])),
            Err(GeometryError::UnsupportedTransform)
        ));
        assert!(
            point
                .coincides_with(&point.transformed(&Matrix4::identity()).unwrap())
                .unwrap()
        );
        let dz = "1e-12".parse::<Real>().unwrap();
        let nearby = point
            .transformed(&Matrix4::affine_translation([0.into(), 0.into(), dz]))
            .unwrap();
        assert!(!point.coincides_with(&nearby).unwrap());
        assert_eq!(
            point.compare_coordinate(&nearby, Axis::Z).unwrap(),
            Ordering::Less
        );
    }

    /// Keep the plane or tensor alive through point aliases and release it with the final alias.
    #[test]
    fn surface_points_own_their_sources_without_cycles() {
        let uv = cubic_parameter()
            .curve_parameter()
            .affine_point(1.into(), 0.into(), 0.into(), 1.into())
            .unwrap();
        for surface in [
            Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap(),
            Surface::rational_bezier(
                vec![
                    vec![Point3::origin(), Point3::new(2.into(), 0.into(), 0.into())],
                    vec![
                        Point3::new(0.into(), 1.into(), 0.into()),
                        Point3::new(2.into(), 1.into(), 0.into()),
                    ],
                ],
                vec![
                    vec![Real::one(), Real::from(2)],
                    vec![Real::one(), Real::from(2)],
                ],
            )
            .unwrap(),
        ] {
            // The surface owner has no weak handles. Watch a token
            // held exclusively by this definition until its destruction.
            let mut surface = surface;
            let data = triomphe::Arc::get_mut(&mut surface.data).unwrap();
            let weak = Arc::downgrade(data.lifetime.insert(Arc::new(())));
            assert_eq!(weak.strong_count(), 1);
            let deny = || surface.point_at(&uv);
            if surface.plane_origin().is_some() {
                exhausted::<SurfacePointImage3<()>, _>(0, deny);
            } else {
                exhausted::<SurfacePointImage3<RationalSurfacePoint>, _>(0, deny);
            }
            let point = surface.point_at(&uv).unwrap();
            assert!(point.coincides_with(&point.clone()).unwrap());
            assert!(point.try_coordinates().is_none());
            drop(surface);
            assert!(weak.upgrade().is_some());
            let alias = point.clone();
            drop(point);
            assert!(weak.upgrade().is_some());
            assert_eq!(
                alias
                    .compare_linear_form(&Vector3::z(), &Real::zero())
                    .unwrap(),
                Ordering::Equal
            );
            drop(alias);
            assert!(weak.upgrade().is_none());
        }
    }

    /// Verify that a selected planar curve point still supplies bounds and a zero normal component after its source handle drops.
    #[test]
    fn selected_planar_points_keep_sources_alive_without_cycles() {
        let parameter = cubic_parameter();
        let source: Curve2 = hypercurve::CubicBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 1),
            Point2::from_values(2, 1),
            Point2::from_values(3, 0),
        )
        .try_into()
        .unwrap();
        let mut curve =
            Curve3::planar_image(source, Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let weak = curve.observe_lifetime();
        exhausted::<CurvePointImage3, _>(0, || curve.point_at(&parameter));
        let point = curve.point_at(&parameter).unwrap();
        drop(curve);
        assert!(weak.upgrade().is_some());
        point.bounds().unwrap();
        assert_eq!(
            point
                .compare_linear_form(&Vector3::z(), &Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        let alias = point.clone();
        drop(point);
        assert!(weak.upgrade().is_some());
        drop(alias);
        assert!(weak.upgrade().is_none());
    }

    /// Check that an x comparison prepares only the xy projection and that dropping the last point releases its curve.
    #[test]
    fn lazy_projected_points_keep_the_source_alive_without_an_ownership_cycle() {
        let mut curve = Curve3::rational_bezier(
            [-5, -7, -9, -11, -13, 145]
                .map(|n| {
                    Point3::new(
                        (Real::from(n) / Real::from(5)).unwrap(),
                        Real::zero(),
                        Real::zero(),
                    )
                })
                .to_vec(),
            vec![Real::one(); 6],
        )
        .unwrap();
        let crate::CurveParameterLocation::Parameters(parameters) =
            curve.parameters_of(Point3::origin()).unwrap()
        else {
            panic!("expected a selected root");
        };
        let source = curve.observe_lifetime();
        exhausted::<CurvePointImage3, _>(0, || curve.point_at(&parameters[0]));
        let selected = curve.point_at(&parameters[0]).unwrap();
        assert!(selected.try_coordinates().is_none());
        assert!(curve.data.projections.get().is_none());
        drop(curve);
        assert!(source.upgrade().is_some());
        let PointData3::CurveImage(image) = &selected.data else {
            unreachable!()
        };
        let origin = GeometricPoint3::from_coordinates(Point3::origin());
        exhausted::<CurveProjections3, _>(0, || selected.compare_coordinate(&origin, Axis::X));
        assert!(image.curve.data.projections.get().is_none());
        let PointProjections3::Native { xy, xz } = &image.projections else {
            panic!("native projection required")
        };
        assert!(xy.get().is_none() && xz.get().is_none());
        assert_eq!(
            selected.compare_coordinate(&origin, Axis::X).unwrap(),
            Ordering::Equal
        );
        assert!(xy.get().is_some());
        assert!(xz.get().is_none());
        let projections = image.curve.data.projections.get().unwrap();
        assert!(projections.xy.get().is_some());
        assert!(projections.xz.get().is_none());
        selected.bounds().unwrap();
        let alias = selected.clone();
        drop(selected);
        assert!(source.upgrade().is_some());
        drop(alias);
        assert!(
            source.upgrade().is_none(),
            "prepared projections must not retain their spatial owner"
        );
    }
}
