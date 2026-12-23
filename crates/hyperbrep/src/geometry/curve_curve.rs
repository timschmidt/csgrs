//! Exact incidences between finite spatial curves, including isolated parameter pairs
//! and positive-length overlaps with a reusable chart correspondence.
//!
//! For a line `A + t d` and a rational curve `C(s)`, the affine map
//! `p -> (n1·(p - A), n2·(p - A))` with `n1, n2` spanning the normal plane of
//! `d` sends `C` to a planar curve of the same family, weights, knots and
//! parameter; the curve meets the line exactly where that image meets the
//! origin. Hypercurve's complete point location supplies every such `s`, and
//! the line parameter `t = d·(C(s) - A)/|d|^2` is read from a second affine
//! image at the same selected `s`, so no coordinate root is formed separately.

use super::spline::{RationalNet, rational_net};
use super::*;
use crate::reservation::{collect_geometry, geometry_vec, push_geometry};
use hypercurve::CurvePointLocations2;

mod overlap;
/// Reversing an operand can pair the lower bound of one interval with the upper bound of the other.
pub use overlap::CurveCurveOverlap;

/// One isolated exact incidence between two spatial curves.
#[derive(Clone, Debug)]
pub struct CurveCurvePoint {
    /// Parameter on the first curve.
    pub first: Parameter,
    /// Parameter on the second curve.
    pub second: Parameter,
    /// Exact common point, retaining selected source evidence when needed.
    pub point: GeometricPoint3,
}

/// Complete exact incidence between two finite spatial curves.
#[derive(Clone, Debug)]
pub enum CurveCurveIntersection {
    /// The curves do not meet.
    None,
    /// The curves meet at isolated exact points, ordered by first parameter.
    Points(
        /// Each visit carries its source parameter on both operands.
        Vec<CurveCurvePoint>,
    ),
    /// One closed coincident range with its reusable parameter correspondence.
    Overlap(
        /// The component used to transfer a split or query between operands.
        CurveCurveOverlap,
    ),
    /// Several coincident ranges, or isolated points together with ranges.
    /// For lifted planar and tensor-source contacts, the point list retains each
    /// isolated pair outside the reported correspondences.
    Components {
        /// Isolated incidences, ordered by first parameter.
        points: Vec<CurveCurvePoint>,
        /// Coincident components with bounds and a parameter map for each pair of charts.
        overlaps: Vec<CurveCurveOverlap>,
    },
}

impl Curve3 {
    /// Intersects this finite curve with another finite curve.
    ///
    /// Line pairs, and lines against positive-weight rational Bézier or NURBS
    /// curves (in either order), return isolated contacts with exact parameters
    /// on both curves. Collinear line segments can also return an overlap.
    /// Coplanar rational curves and planar images use their common plane
    /// when both parameter charts can be lifted. Changing frames on a planar
    /// image requires a certified planar similarity. A solver refusal while
    /// transforming the source retains its [planar cause](GeometryError::PlanarCurve).
    /// Open overlaps and collapsed parameter components in that route
    /// return an unsupported result. A line crossing a planar image’s plane
    /// is located on the image. For a rational curve with isolated plane
    /// crossings, match their parameters against the projected curve's
    /// contacts. A projected overlap, collapsed component or incomplete
    /// report can require a separate point-location query at each crossing.
    /// That query must return isolated visits. A solver refusal propagates
    /// before a partial intersection can be used.
    /// Lines against circular or elliptic arcs solve one exact quadratic
    /// (coplanar) or locate the single plane crossing, with arc parameters from
    /// the arc's exact point location. Circular arcs meet on their radical line
    /// (coplanar) or on the line of their planes (otherwise), with both arc
    /// parameters exact; arcs of one circle return their exact coincident
    /// ranges and touching points in both charts. Both spatial ranges have
    /// increasing bounds. Use [`CurveCurveOverlap::second_parameter`] or
    /// [`CurveCurveOverlap::first_parameter`] to transfer a parameter. A full-turn seam
    /// inside the overlap separates two range pairs even when the image is connected.
    /// Conic arcs against rational
    /// curves use an exact Bernstein numerator (coplanar) or plane contacts;
    /// arc angles need scalar contact points. Conic pairs other than two
    /// circles cover the first conic by four exact rational quadratic quarter
    /// spans and reuse that route. Tensor-image curves on one
    /// exact tensor meet where their UV sources meet. Noncoplanar rational
    /// Bézier/NURBS pairs use an exact planar projection whose candidates
    /// are confirmed by spatial coincidence. A shared planar component can
    /// prompt another projection. Incomplete replay as the first blocker
    /// stops this search. In both projection routes a resource refusal
    /// or explicit undefined predicate on any span precludes fallback.
    /// A rational curve lying along
    /// a line, unresolved shared components in the noncoplanar projection
    /// route, and curve families outside these dispatch paths can fail with
    /// [`GeometryError::UnsupportedIntersection`].
    ///
    /// Family selection borrows the rational control net. Projecting it
    /// requires new planar controls, weights and any spline knots. A
    /// refused reservation for these arrays returns `Numeric(Exhausted)`
    /// before reporting contacts. The same applies to contact and overlap
    /// buffers and radical candidates for selected conic contacts.
    /// An invalid candidate comparison stops the query. Direct line–conic
    /// and circle–circle quadratic roots stay inline until clipping.
    /// Scalar operations, solver tables, shared correspondence records
    /// and planar constructors allocate separately.
    pub fn intersect_curve(&self, other: &Self) -> GeometryResult<CurveCurveIntersection> {
        crate::context::strict(|| {
            match (self.line_endpoints(), other.line_endpoints()) {
                (Some(first), Some(second)) => return intersect_lines(self, first, second),
                (Some(line), None) if rational_net(other).is_some() => {
                    return intersect_line_curve(self, line, other);
                }
                (None, Some(line)) if rational_net(self).is_some() => {
                    return swap(intersect_line_curve(other, line, self)?);
                }
                (Some(line), None) => {
                    if let CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) =
                        &other.data.geometry
                    {
                        return intersect_line_conic(self, line, other, arc);
                    }
                }
                (None, Some(line)) => {
                    if let CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) =
                        &self.data.geometry
                    {
                        return swap(intersect_line_conic(other, line, self, arc)?);
                    }
                }
                _ => {}
            }
            if let (CurveGeometry3::CircleArc(first), CurveGeometry3::CircleArc(second)) =
                (&self.data.geometry, &other.data.geometry)
            {
                return intersect_circles(self, first, other, second);
            }
            match (&self.data.geometry, &other.data.geometry) {
                (
                    CurveGeometry3::CircleArc(first) | CurveGeometry3::EllipseArc(first),
                    CurveGeometry3::CircleArc(second) | CurveGeometry3::EllipseArc(second),
                ) => return intersect_conic_pair(self, first, other, second),
                (CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc), _)
                    if rational_net(other).is_some() =>
                {
                    return intersect_conic_rational(self, arc, other);
                }
                (_, CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc))
                    if rational_net(self).is_some() =>
                {
                    return swap(intersect_conic_rational(other, arc, self)?);
                }
                _ => {}
            }
            if let (CurveGeometry3::TensorImage(first), CurveGeometry3::TensorImage(second)) =
                (&self.data.geometry, &other.data.geometry)
            {
                return intersect_tensor_images(self, first, other, second);
            }
            if let Some(result) = intersect_coplanar(self, other)? {
                return Ok(result);
            }
            match (&self.data.geometry, &other.data.geometry) {
                (CurveGeometry3::Line(_), CurveGeometry3::PlanarImage(image)) => {
                    intersect_line_planar_image(self, other, image)
                }
                (CurveGeometry3::PlanarImage(image), CurveGeometry3::Line(_)) => {
                    swap(intersect_line_planar_image(other, self, image)?)
                }
                (CurveGeometry3::PlanarImage(image), _) if rational_net(other).is_some() => {
                    intersect_planar_image_rational(self, image, other)
                }
                (_, CurveGeometry3::PlanarImage(image)) if rational_net(self).is_some() => {
                    swap(intersect_planar_image_rational(other, image, self)?)
                }
                _ => match (rational_net(self), rational_net(other)) {
                    (Some(first), Some(second)) => {
                        intersect_rational_pair(self, &first, other, &second)
                    }
                    _ => Err(GeometryError::UnsupportedIntersection),
                },
            }
        })
    }
}

/// Exchange operand charts and certify the order of isolated contacts on the
/// new first curve before publishing them.
fn swap(mut result: CurveCurveIntersection) -> GeometryResult<CurveCurveIntersection> {
    let points = match &mut result {
        CurveCurveIntersection::None => return Ok(result),
        CurveCurveIntersection::Overlap(overlap) => {
            overlap.swap();
            return Ok(result);
        }
        CurveCurveIntersection::Points(points)
        | CurveCurveIntersection::Components { points, .. } => points,
    };
    for point in points.iter_mut() {
        std::mem::swap(&mut point.first, &mut point.second);
    }
    sort_by_first(points)?;
    if let CurveCurveIntersection::Components { overlaps, .. } = &mut result {
        for overlap in overlaps {
            overlap.swap();
        }
    }
    Ok(result)
}

/// Stably order isolated incidences by first-curve parameter. Propagate the
/// first failed comparison so a partially sorted local vector cannot be published.
fn sort_by_first(points: &mut [CurveCurvePoint]) -> GeometryResult<()> {
    for index in 1..points.len() {
        let mut position = index;
        while position > 0
            && points[position - 1]
                .first
                .compare(&points[position].first)?
                == Ordering::Greater
        {
            points.swap(position - 1, position);
            position -= 1;
        }
    }
    Ok(())
}

/// Compare represented scalars under the strict geometry predicate policy.
fn order(first: &Real, second: &Real) -> GeometryResult<Ordering> {
    decided_order(compare_reals(first, second, crate::STRICT_PREDICATES))
}

/// Test both inclusive endpoints of the affine line parameter domain.
fn in_unit(value: &Real) -> GeometryResult<bool> {
    Ok(order(value, &Real::zero())? != Ordering::Less
        && order(value, &Real::one())? != Ordering::Greater)
}

/// Solve line parameters in space and clip collinear images to their shared interval.
fn intersect_lines(
    first: &Curve3,
    (a, a_end): (&Point3, &Point3),
    (b, b_end): (&Point3, &Point3),
) -> GeometryResult<CurveCurveIntersection> {
    let d = a_end - a;
    let e = b_end - b;
    let offset = b - a;
    let normal = d.cross(&e);
    let normal_squared = normal.norm_squared();
    if order(&normal_squared, &Real::zero())? != Ordering::Equal {
        if order(&offset.dot(&normal), &Real::zero())? != Ordering::Equal {
            return Ok(CurveCurveIntersection::None);
        }
        let t =
            (offset.cross(&e).dot(&normal) / &normal_squared).map_err(GeometryError::Numeric)?;
        let s =
            (offset.cross(&d).dot(&normal) / &normal_squared).map_err(GeometryError::Numeric)?;
        if !in_unit(&t)? || !in_unit(&s)? {
            return Ok(CurveCurveIntersection::None);
        }
        return Ok(CurveCurveIntersection::Points(geometry_vec([
            CurveCurvePoint {
                point: first.evaluate_real(&t)?.into(),
                first: t.into(),
                second: s.into(),
            },
        ])?));
    }
    // Parallel supports meet only when collinear.
    if order(&offset.cross(&d).norm_squared(), &Real::zero())? != Ordering::Equal {
        return Ok(CurveCurveIntersection::None);
    }
    let d_squared = d.norm_squared();
    let start = (offset.dot(&d) / &d_squared).map_err(GeometryError::Numeric)?;
    let end = ((b_end - a).dot(&d) / &d_squared).map_err(GeometryError::Numeric)?;
    let (low, high) = if order(&start, &end)? == Ordering::Less {
        (start.clone(), end.clone())
    } else {
        (end.clone(), start.clone())
    };
    let low = if order(&low, &Real::zero())? == Ordering::Less {
        Real::zero()
    } else {
        low
    };
    let high = if order(&high, &Real::one())? == Ordering::Greater {
        Real::one()
    } else {
        high
    };
    // Second-line parameter of a first-line parameter t: (t - start)/(end - start).
    let span = &end - &start;
    let second_of = |t: &Real| ((t - &start) / &span).map_err(GeometryError::Numeric);
    match order(&low, &high)? {
        Ordering::Greater => Ok(CurveCurveIntersection::None),
        Ordering::Equal => Ok(CurveCurveIntersection::Points(geometry_vec([
            CurveCurvePoint {
                point: first.evaluate_real(&low)?.into(),
                second: second_of(&low)?.into(),
                first: low.into(),
            },
        ])?)),
        Ordering::Less => {
            let (s_low, s_high) = (second_of(&low)?, second_of(&high)?);
            let (s_low, s_high) = if order(&s_low, &s_high)? == Ordering::Less {
                (s_low, s_high)
            } else {
                (s_high, s_low)
            };
            let scale = (Real::one() / &span).map_err(GeometryError::Numeric)?;
            let offset = -start * &scale;
            Ok(CurveCurveIntersection::Overlap(CurveCurveOverlap::affine(
                ParameterRange::new(low.into(), high.into())?,
                ParameterRange::new(s_low.into(), s_high.into())?,
                scale,
                offset,
            )))
        }
    }
}

/// Locate the origin in the rational net projected normal to the line. Recover
/// the axial parameter for each visit and clip both finite domains. A constant
/// axial coordinate is reused directly. A projected interval or whole net on
/// the line requires an overlap correspondence and returns an unsupported error.
fn intersect_line_curve(
    line: &Curve3,
    (a, a_end): (&Point3, &Point3),
    curve: &Curve3,
) -> GeometryResult<CurveCurveIntersection> {
    let Some(net) = rational_net(curve) else {
        return Err(GeometryError::UnsupportedIntersection);
    };
    let d = a_end - a;
    let mut first = d.cross(&Vector3::x());
    if order(&first.norm_squared(), &Real::zero())? == Ordering::Equal {
        first = d.cross(&Vector3::y());
    }
    let second = d.cross(&first);
    let relative = |p: &Point3| p - a;
    // A curve whose whole control net lies on the line lies along it.
    let mut on_line = true;
    for control in net.controls {
        let r = relative(control);
        if order(&first.dot(&r), &Real::zero())? != Ordering::Equal
            || order(&second.dot(&r), &Real::zero())? != Ordering::Equal
        {
            on_line = false;
            break;
        }
    }
    if on_line {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let normal_image = net.project(|p| {
        let r = relative(p);
        Ok(CurvePoint2::new(first.dot(&r), second.dot(&r)))
    })?;
    let d_squared = d.norm_squared();
    let along = collect_geometry(
        net.controls
            .iter()
            .map(|p| (d.dot(&relative(p)) / &d_squared).map_err(GeometryError::Numeric)),
    )?;
    // A constant line coordinate needs no planar image.
    let constant = {
        let mut constant = true;
        for value in &along[1..] {
            if order(value, &along[0])? != Ordering::Equal {
                constant = false;
                break;
            }
        }
        constant
    };
    let along_image = if constant {
        None
    } else {
        let mut points = reserved_geometry_buffer(along.len())?;
        points.extend(
            along
                .iter()
                .map(|value| CurvePoint2::new(value.clone(), Real::zero())),
        );
        Some(net.image(points)?)
    };
    let locations =
        match normal_image.point_locations(&CurvePoint2::new(Real::zero(), Real::zero()).into())? {
            CurvePointLocations2::EntireCurve | CurvePointLocations2::Components(_) => {
                return Err(GeometryError::UnsupportedIntersection);
            }
            CurvePointLocations2::Locations(locations) => locations,
        };
    let line_domain = line.domain();
    let curve_domain = curve.domain();
    let mut points = Vec::new();
    for location in locations {
        let selected = location.parameter()?;
        let s = Parameter::from_curve(&selected)?;
        if !curve_domain.contains(&s)? {
            continue;
        }
        let t = match &along_image {
            None => Parameter::from_real(along[0].clone()),
            Some(image) => Parameter::from_curve(
                &image
                    .point_at(&selected)?
                    .affine_form(Real::one(), Real::zero(), Real::zero())
                    .parameter()?,
            )?,
        };
        if !line_domain.contains(&t)? {
            continue;
        }
        push_geometry(
            &mut points,
            CurveCurvePoint {
                point: curve.point_at(&s)?,
                first: t,
                second: s,
            },
        )?;
    }
    sort_by_first(&mut points)?;
    Ok(if points.is_empty() {
        CurveCurveIntersection::None
    } else {
        CurveCurveIntersection::Points(points)
    })
}

/// A curve's exact image in a plane frame and its affine map back to the
/// spatial chart: `spatial = scale * planar + offset`.
struct PlanarView {
    /// Projected geometry in the common plane or tensor UV chart.
    curve: Curve2,
    /// Signed slope mapping the planar parameter to the spatial parameter.
    scale: Real,
    /// Spatial parameter at planar parameter zero.
    offset: Real,
}

/// The plane frame `(origin, u, v)` of a planar image, or of three
/// noncollinear controls of a line or rational net.
fn plane_frame(curve: &Curve3) -> GeometryResult<Option<(Point3, Vector3, Vector3)>> {
    if let CurveGeometry3::PlanarImage(image) = &curve.data.geometry {
        return Ok(Some((
            image.origin.clone(),
            image.u.clone(),
            image.v.clone(),
        )));
    }
    let endpoints;
    let controls = match (curve.line_endpoints(), rational_net(curve)) {
        (Some((a, b)), _) => {
            endpoints = [a.clone(), b.clone()];
            &endpoints[..]
        }
        (None, Some(net)) => net.controls,
        (None, None) => return Ok(None),
    };
    let origin = controls[0].clone();
    for (i, a) in controls.iter().enumerate().skip(1) {
        let u = a - &origin;
        for b in &controls[i + 1..] {
            let v = b - &origin;
            if order(&u.cross(&v).norm_squared(), &Real::zero())? != Ordering::Equal {
                return Ok(Some((origin, u, v)));
            }
        }
    }
    Ok(None)
}

/// The curve's exact image in the frame's plane, or `None` when it does not
/// lie in that plane or has no admitted planar view. An alternative spatial
/// proof can bypass an ordinary planar blocker. Invalid source data and
/// exhausted solver work propagate before another proof can run.
fn planar_view(
    curve: &Curve3,
    (origin, u, v): &(Point3, Vector3, Vector3),
) -> GeometryResult<Option<PlanarView>> {
    let normal = u.cross(v);
    let on_plane = |p: &Point3| -> GeometryResult<bool> {
        Ok(order(&normal.dot(&(p - origin)), &Real::zero())? == Ordering::Equal)
    };
    let project = |p: &Point3| -> GeometryResult<CurvePoint2> {
        let projected = project_point_to_plane_frame(origin, u, v, p)?;
        Ok(CurvePoint2::new(projected.x, projected.y))
    };
    if let Some((a, b)) = curve.line_endpoints() {
        if !on_plane(a)? || !on_plane(b)? {
            return Ok(None);
        }
        return Ok(Some(PlanarView {
            curve: Curve2::from(LineSeg2::try_new(project(a)?, project(b)?)?),
            scale: Real::one(),
            offset: Real::zero(),
        }));
    }
    if let Some(net) = rational_net(curve) {
        let mut points = reserved_geometry_buffer(net.controls.len())?;
        for control in net.controls {
            if !on_plane(control)? {
                return Ok(None);
            }
            points.push(project(control)?);
        }
        return Ok(Some(PlanarView {
            curve: net.image(points)?,
            scale: Real::one(),
            offset: Real::zero(),
        }));
    }
    if let CurveGeometry3::PlanarImage(image) = &curve.data.geometry {
        // The image's own plane must be the frame's plane.
        if order(
            &normal.cross(&image.u.cross(&image.v)).norm_squared(),
            &Real::zero(),
        )? != Ordering::Equal
            || !on_plane(&image.origin)?
        {
            return Ok(None);
        }
        let materialized = match image.materialize_plane_projection(origin, u, v) {
            Ok(materialized) => materialized,
            Err(error @ GeometryError::PlanarCurve(_)) if error.allows_alternative_proof() => {
                return Ok(None);
            }
            Err(GeometryError::UnsupportedIntersection) => return Ok(None),
            Err(error) => return Err(error),
        };
        let Some((scale, offset)) = materialized
            .correspondence
            .affine_coefficients()
            .map(|(scale, offset)| (scale.clone(), offset.clone()))
        else {
            return Ok(None);
        };
        return Ok(Some(PlanarView {
            curve: materialized.curve,
            scale,
            offset,
        }));
    }
    Ok(None)
}

/// Intersect two exact views in one plane when both spatial curves admit that frame.
fn intersect_coplanar(
    first: &Curve3,
    second: &Curve3,
) -> GeometryResult<Option<CurveCurveIntersection>> {
    // Prefer a planar image's frame so its source needs no change of frame.
    let frame = match (&first.data.geometry, &second.data.geometry) {
        (_, CurveGeometry3::PlanarImage(_)) => plane_frame(second)?,
        _ => match plane_frame(first)? {
            Some(frame) => Some(frame),
            None => plane_frame(second)?,
        },
    };
    let Some(frame) = frame else {
        return Ok(None);
    };
    let (Some(a), Some(b)) = (planar_view(first, &frame)?, planar_view(second, &frame)?) else {
        return Ok(None);
    };
    intersect_planar_views(first, &a, second, &b).map(Some)
}

/// A line not lying in a planar image's plane meets it at most at the line's
/// single plane crossing, which is located exactly on the planar source.
fn intersect_line_planar_image(
    line: &Curve3,
    curve: &Curve3,
    image: &PlanarCurve3,
) -> GeometryResult<CurveCurveIntersection> {
    let plane = Surface::plane(image.origin.clone(), image.u.clone(), image.v.clone())?;
    let crossing = match plane.intersect_curve(line)? {
        CurveSurfaceIntersection::None => return Ok(CurveCurveIntersection::None),
        CurveSurfaceIntersection::Points(mut points) if points.len() == 1 => points.remove(0),
        // A coplanar line was handled by the planar route.
        _ => return Err(GeometryError::UnsupportedIntersection),
    };
    let Some(point) = crossing.point.try_coordinates() else {
        return Err(GeometryError::UnsupportedIntersection);
    };
    let parameters = match curve.parameters_of(point)? {
        CurveParameterLocation::None => return Ok(CurveCurveIntersection::None),
        CurveParameterLocation::Parameters(parameters) => parameters,
        CurveParameterLocation::EntireDomain | CurveParameterLocation::Components(_) => {
            return Err(GeometryError::UnsupportedIntersection);
        }
    };
    let mut points = reserved_geometry_buffer(parameters.len())?;
    points.extend(parameters.into_iter().map(|parameter| CurveCurvePoint {
        first: crossing.parameter.clone(),
        second: parameter,
        point: crossing.point.clone(),
    }));
    Ok(CurveCurveIntersection::Points(points))
}

/// Every spatial incidence of two curves projects to an incidence of their
/// images under a linear map with a one-dimensional kernel, which keeps each
/// rational family, weight, knot and parameter. The complete planar result
/// supplies candidate parameter pairs; exact spatial coincidence keeps only
/// true incidences. A projection along which the images overlap or collapse
/// is replaced by another direction; persistent overlaps stay typed.
fn intersect_rational_pair(
    first: &Curve3,
    a: &RationalNet<'_>,
    second: &Curve3,
    b: &RationalNet<'_>,
) -> GeometryResult<CurveCurveIntersection> {
    let directions = [
        Vector3::z(),
        Vector3::x(),
        Vector3::y(),
        Vector3::new([1.into(), 2.into(), 3.into()]),
    ];
    'direction: for direction in &directions {
        let mut e1 = direction.cross(&Vector3::x());
        if order(&e1.norm_squared(), &Real::zero())? == Ordering::Equal {
            e1 = direction.cross(&Vector3::y());
        }
        let e2 = direction.cross(&e1);
        let project = |net: &RationalNet<'_>| -> GeometryResult<Option<Curve2>> {
            let mut points = reserved_geometry_buffer(net.controls.len())?;
            points.extend(net.controls.iter().map(|p| {
                let p = Vector3::from(p.clone());
                CurvePoint2::new(e1.dot(&p), e2.dot(&p))
            }));
            let mut collapsed = true;
            for point in &points[1..] {
                if order(point.x(), points[0].x())? != Ordering::Equal
                    || order(point.y(), points[0].y())? != Ordering::Equal
                {
                    collapsed = false;
                    break;
                }
            }
            Ok(if collapsed {
                None
            } else {
                Some(net.image(points)?)
            })
        };
        let (Some(first_image), Some(second_image)) = (project(a)?, project(b)?) else {
            continue;
        };
        let intersection = first_image.intersect_curve(&second_image)?;
        if let Some(kind) = crate::error::first_pair_blocker(
            intersection.blockers().iter().map(|pair| pair.kind()),
        )? {
            match kind {
                hypercurve::CurveIntersectionPairBlockerKind2::SharedComponent => {
                    continue 'direction;
                }
                hypercurve::CurveIntersectionPairBlockerKind2::Uncertain(reason) => {
                    return Err(GeometryError::PlanarClassificationUnresolved(*reason));
                }
                hypercurve::CurveIntersectionPairBlockerKind2::IncompleteReplay => {
                    return Err(GeometryError::UnsupportedIntersection);
                }
            }
        }
        if !intersection.overlaps().is_empty() || !intersection.parameter_components().is_empty() {
            continue;
        }
        let mut points = Vec::new();
        for contact in intersection.contacts() {
            let t = Parameter::from_curve(&contact.first().parameter()?)?;
            let s = Parameter::from_curve(&contact.second().parameter()?)?;
            if !first.domain().contains(&t)? || !second.domain().contains(&s)? {
                continue;
            }
            let point = first.point_at(&t)?;
            if point.coincides_with(&second.point_at(&s)?)? {
                push_geometry(
                    &mut points,
                    CurveCurvePoint {
                        point,
                        first: t,
                        second: s,
                    },
                )?;
            }
        }
        sort_by_first(&mut points)?;
        return Ok(if points.is_empty() {
            CurveCurveIntersection::None
        } else {
            CurveCurveIntersection::Points(points)
        });
    }
    Err(GeometryError::UnsupportedIntersection)
}

/// A rational curve not lying in a planar image's plane meets the image only
/// at its complete plane contacts. Each contact's plane-frame coordinates are
/// the rational curve's exact projection evaluated at the same selected
/// parameter, which is located on the planar source without forming
/// independent coordinates.
fn intersect_planar_image_rational(
    curve: &Curve3,
    image: &PlanarCurve3,
    other: &Curve3,
) -> GeometryResult<CurveCurveIntersection> {
    let net = rational_net(other).expect("caller checked a rational net");
    let plane = Surface::plane(image.origin.clone(), image.u.clone(), image.v.clone())?;
    let contacts = match plane.intersect_curve(other)? {
        CurveSurfaceIntersection::None => return Ok(CurveCurveIntersection::None),
        CurveSurfaceIntersection::Points(points) => points,
        // A coplanar curve was handled by the planar route.
        _ => return Err(GeometryError::UnsupportedIntersection),
    };
    let materialized = image.materialize_plane_projection(&image.origin, &image.u, &image.v)?;
    let (scale, offset) = materialized
        .correspondence
        .affine_coefficients()
        .map(|(scale, offset)| (scale.clone(), offset.clone()))
        .ok_or(GeometryError::UnsupportedIntersection)?;
    let projected = net.project(|p| {
        let point = project_point_to_plane_frame(&image.origin, &image.u, &image.v, p)?;
        Ok(CurvePoint2::new(point.x, point.y))
    })?;
    // At a plane contact s the projection is the contact point. Match s
    // against a complete list of isolated projected contacts when available.
    // Otherwise locate the projected point itself, keeping its selected
    // parameter. Hypercurve returns resource refusals as errors before
    // publishing a report, including for pairs with other blockers.
    // Preserve any explicit undefined predicate before switching routes.
    let planar = materialized.curve.intersect_curve(&projected)?;
    let planar_contacts =
        if crate::error::first_pair_blocker(planar.blockers().iter().map(|pair| pair.kind()))?
            .is_none()
            && planar.overlaps().is_empty()
            && planar.parameter_components().is_empty()
        {
            let mut pairs = reserved_geometry_buffer(planar.contacts().len())?;
            for contact in planar.contacts() {
                pairs.push((
                    Parameter::from_curve(&contact.first().parameter()?)?,
                    Parameter::from_curve(&contact.second().parameter()?)?,
                ));
            }
            Some(pairs)
        } else {
            None
        };
    let mut points = Vec::new();
    for contact in contacts {
        let sources: Vec<Parameter> = match &planar_contacts {
            Some(pairs) => {
                let mut sources = Vec::new();
                for (source, along) in pairs {
                    if along.compare(&contact.parameter)? == Ordering::Equal {
                        push_geometry(&mut sources, source.clone())?;
                    }
                }
                sources
            }
            None => {
                let uv = projected.point_at(&contact.parameter.curve_parameter())?;
                match materialized.curve.point_locations(&uv)? {
                    CurvePointLocations2::EntireCurve | CurvePointLocations2::Components(_) => {
                        return Err(GeometryError::UnsupportedIntersection);
                    }
                    CurvePointLocations2::Locations(locations) => collect_geometry(
                        locations
                            .into_iter()
                            .map(|location| Parameter::from_curve(&location.parameter()?)),
                    )?,
                }
            }
        };
        for source in sources {
            let parameter = source.affine_image(&scale, &offset)?;
            if curve.domain().contains(&parameter)? {
                push_geometry(
                    &mut points,
                    CurveCurvePoint {
                        first: parameter,
                        second: contact.parameter.clone(),
                        point: contact.point.clone(),
                    },
                )?;
            }
        }
    }
    sort_by_first(&mut points)?;
    Ok(if points.is_empty() {
        CurveCurveIntersection::None
    } else {
        CurveCurveIntersection::Points(points)
    })
}

/// A line against a circular or elliptic arc `C + rx cos(θ) X + ry sin(θ) Y`
/// with orthonormal `X, Y`. A coplanar line satisfies the exact quadratic
/// `ry^2 (α + t a)^2 + rx^2 (β + t b)^2 = rx^2 ry^2`; a line crossing the plane
/// meets it at most at its single crossing. Arc parameters, including seam
/// visits, come from the arc's exact point location.
fn intersect_line_conic(
    line: &Curve3,
    (start, end): (&Point3, &Point3),
    curve: &Curve3,
    arc: &EllipseArc3,
) -> GeometryResult<CurveCurveIntersection> {
    let direction = end - start;
    let normal = arc.x.cross(&arc.y);
    let relative = start - &arc.center;
    let zero = |value: &Real| -> GeometryResult<bool> {
        Ok(order(value, &Real::zero())? == Ordering::Equal)
    };
    let along_normal = normal.dot(&direction);
    let offset = normal.dot(&relative);
    let parameters = if zero(&along_normal)? {
        if !zero(&offset)? {
            return Ok(CurveCurveIntersection::None);
        }
        let (alpha, beta) = (relative.dot(&arc.x), relative.dot(&arc.y));
        let (da, db) = (direction.dot(&arc.x), direction.dot(&arc.y));
        let rx2 = &arc.x_radius * &arc.x_radius;
        let ry2 = &arc.y_radius * &arc.y_radius;
        let a = &ry2 * &da * &da + &rx2 * &db * &db;
        let b = Real::from(2) * (&ry2 * &alpha * &da + &rx2 * &beta * &db);
        let c = &ry2 * &alpha * &alpha + &rx2 * &beta * &beta - &rx2 * &ry2;
        match quadratic_roots(a, b, c)? {
            QuadraticRoots::Finite(roots) => roots.map(|root| root.map(|(t, _)| t)),
            // A nonzero in-plane direction keeps the leading coefficient positive.
            QuadraticRoots::All => return Err(GeometryError::UnsupportedIntersection),
        }
    } else {
        [
            Some(((-offset) / along_normal).map_err(GeometryError::Numeric)?),
            None,
        ]
    };
    let mut points = Vec::new();
    for t in parameters.into_iter().flatten() {
        if !in_unit(&t)? {
            continue;
        }
        let point = line.evaluate_real(&t)?;
        let visits = match curve.parameters_of(&point)? {
            CurveParameterLocation::None => continue,
            CurveParameterLocation::Parameters(parameters) => parameters,
            CurveParameterLocation::EntireDomain | CurveParameterLocation::Components(_) => {
                return Err(GeometryError::UnsupportedIntersection);
            }
        };
        for visit in visits {
            push_geometry(
                &mut points,
                CurveCurvePoint {
                    first: t.clone().into(),
                    second: visit,
                    point: point.clone().into(),
                },
            )?;
        }
    }
    sort_by_first(&mut points)?;
    Ok(if points.is_empty() {
        CurveCurveIntersection::None
    } else {
        CurveCurveIntersection::Points(points)
    })
}

/// Two circular arcs. Common points lie on a line: the radical line of
/// coplanar circles, or the intersection line of their planes. That line is
/// intersected exactly with the first circle, candidates are kept only on the
/// second circle, and both arc parameters come from exact point location.
fn intersect_circles(
    first_curve: &Curve3,
    first: &EllipseArc3,
    second_curve: &Curve3,
    second: &EllipseArc3,
) -> GeometryResult<CurveCurveIntersection> {
    let zero = |value: &Real| -> GeometryResult<bool> {
        Ok(order(value, &Real::zero())? == Ordering::Equal)
    };
    let n1 = first.x.cross(&first.y);
    let n2 = second.x.cross(&second.y);
    let (r1, r2) = (&first.x_radius, &second.x_radius);
    let between = &second.center - &first.center;
    let direction = n1.cross(&n2);
    let (origin, along) = if zero(&direction.norm_squared())? {
        // Parallel planes: distinct planes miss; coplanar circles meet on the
        // radical line 2 (c2 - c1)·(p - c1) = |c2 - c1|^2 + r1^2 - r2^2.
        if !zero(&n1.dot(&between))? {
            return Ok(CurveCurveIntersection::None);
        }
        let distance = between.norm_squared();
        if zero(&distance)? {
            return if order(r1, r2)? == Ordering::Equal {
                intersect_coincident_arcs(first_curve, second_curve, || {
                    let aligned = order(&n1.dot(&n2), &Real::zero())? == Ordering::Greater;
                    Ok(aligned == (first.direction == second.direction))
                })
            } else {
                Ok(CurveCurveIntersection::None)
            };
        }
        let lambda = ((&distance + r1 * r1 - r2 * r2) / (Real::from(2) * &distance))
            .map_err(GeometryError::Numeric)?;
        (
            first.center.clone() + between.clone() * lambda,
            n1.cross(&between),
        )
    } else {
        // The point of both planes nearest the origin, from n_i·p = d_i.
        let d1 = n1.dot(&Vector3::from(first.center.clone()));
        let d2 = n2.dot(&Vector3::from(second.center.clone()));
        let (n11, n22, n12) = (n1.norm_squared(), n2.norm_squared(), n1.dot(&n2));
        let det = &n11 * &n22 - &n12 * &n12;
        let a = ((&d1 * &n22 - &d2 * &n12) / &det).map_err(GeometryError::Numeric)?;
        let b = ((&d2 * &n11 - &d1 * &n12) / &det).map_err(GeometryError::Numeric)?;
        (
            Point3::origin() + n1.clone() * a + n2.clone() * b,
            direction,
        )
    };
    // |origin + τ along - c1|^2 = r1^2.
    let relative = &origin - &first.center;
    let roots = match quadratic_roots(
        along.norm_squared(),
        Real::from(2) * relative.dot(&along),
        relative.norm_squared() - r1 * r1,
    )? {
        QuadraticRoots::Finite(roots) => roots,
        QuadraticRoots::All => return Err(GeometryError::UnsupportedIntersection),
    };
    let mut points = Vec::new();
    for (tau, _) in roots.into_iter().flatten() {
        let point = origin.clone() + along.clone() * &tau;
        if order(&(&point - &second.center).norm_squared(), &(r2 * r2))? != Ordering::Equal {
            continue;
        }
        let visits = |curve: &Curve3| -> GeometryResult<Vec<Parameter>> {
            Ok(match curve.parameters_of(&point)? {
                CurveParameterLocation::None => Vec::new(),
                CurveParameterLocation::Parameters(parameters) => parameters,
                CurveParameterLocation::EntireDomain | CurveParameterLocation::Components(_) => {
                    return Err(GeometryError::UnsupportedIntersection);
                }
            })
        };
        let second_visits = visits(second_curve)?;
        for t in visits(first_curve)? {
            for s in &second_visits {
                push_geometry(
                    &mut points,
                    CurveCurvePoint {
                        first: t.clone(),
                        second: s.clone(),
                        point: point.clone().into(),
                    },
                )?;
            }
        }
    }
    sort_by_first(&mut points)?;
    Ok(if points.is_empty() {
        CurveCurveIntersection::None
    } else {
        CurveCurveIntersection::Points(points)
    })
}

/// Two arcs of one circle. On the first arc, the overlap can only change at
/// its own endpoints or at the second arc's endpoints; each interval between
/// consecutive boundary parameters is tested at its exact midpoint. Ranges
/// map to the second chart by angular length. At a seam, the second-chart
/// visit of the midpoint selects the correct half even for antipodal endpoints.
/// Uncovered boundary parameters lying on both arcs are isolated contacts.
fn intersect_coincident_arcs(
    first: &Curve3,
    second: &Curve3,
    same_traversal: impl Fn() -> GeometryResult<bool>,
) -> GeometryResult<CurveCurveIntersection> {
    let visits = |curve: &Curve3, point: &Point3| -> GeometryResult<Vec<Parameter>> {
        Ok(match curve.parameters_of(point)? {
            CurveParameterLocation::None => Vec::new(),
            CurveParameterLocation::Parameters(parameters) => parameters,
            CurveParameterLocation::EntireDomain | CurveParameterLocation::Components(_) => {
                return Err(GeometryError::UnsupportedIntersection);
            }
        })
    };
    let real = |parameter: &Parameter| {
        parameter
            .try_real()
            .cloned()
            .ok_or(GeometryError::UnsupportedIntersection)
    };
    let mut boundaries =
        geometry_vec([real(first.domain().start())?, real(first.domain().end())?])?;
    for endpoint in [second.start()?, second.end()?] {
        for visit in visits(first, &endpoint)? {
            push_geometry(&mut boundaries, real(&visit)?)?;
        }
    }
    // Insert into the sorted prefix in the same order as the visits.
    // A duplicate leaves a free slot between that prefix and unread
    // cuts. Compare backwards before moving the next distinct value.
    let mut unique = 0;
    'cut: for read in 0..boundaries.len() {
        let mut index = unique;
        while index > 0 {
            match order(&boundaries[read], &boundaries[index - 1])? {
                Ordering::Less => index -= 1,
                Ordering::Equal => continue 'cut,
                Ordering::Greater => break,
            }
        }
        boundaries.swap(read, unique);
        boundaries[index..=unique].rotate_right(1);
        unique += 1;
    }
    boundaries.truncate(unique);
    let mut covered = reserved_geometry_buffer(unique)?;
    covered.resize(unique, false);
    let mut overlaps = Vec::new();
    for (index, pair) in boundaries.windows(2).enumerate() {
        let (a0, a1) = (&pair[0], &pair[1]);
        let middle = ((a0 + a1) / Real::from(2)).map_err(GeometryError::Numeric)?;
        let middle_visits = visits(second, &first.evaluate_real(&middle)?)?;
        let Some(middle_visit) = middle_visits.first() else {
            continue;
        };
        let length = a1 - a0;
        let starts = visits(second, &first.evaluate_real(a0)?)?;
        let ends = visits(second, &first.evaluate_real(a1)?)?;
        let mut mapped = None;
        'pair: for b0 in &starts {
            for b1 in &ends {
                let (b0r, b1r) = (real(b0)?, real(b1)?);
                let span = &b1r - &b0r;
                if order(&span, &length)? == Ordering::Equal
                    || order(&-span, &length)? == Ordering::Equal
                {
                    let increasing = order(&b0r, &b1r)? == Ordering::Less;
                    // A full turn with a shared seam has identical range bounds and
                    // midpoint in both directions. Its oriented frame selects the lift.
                    if starts.len() > 1 && ends.len() > 1 && increasing != same_traversal()? {
                        continue;
                    }
                    let range = if increasing {
                        ParameterRange::new(b0.clone(), b1.clone())?
                    } else {
                        ParameterRange::new(b1.clone(), b0.clone())?
                    };
                    // The second seam was inserted among the subdivision boundaries,
                    // so this open interval's midpoint has a unique visit. Two
                    // antipodal candidate halves can have identical angular length.
                    if (starts.len() > 1 || ends.len() > 1) && !range.contains(middle_visit)? {
                        continue;
                    }
                    let scale = if increasing {
                        Real::one()
                    } else {
                        -Real::one()
                    };
                    let offset = b0r - &scale * a0;
                    mapped = Some(CurveCurveOverlap::affine(
                        ParameterRange::new(a0.clone().into(), a1.clone().into())?,
                        range,
                        scale,
                        offset,
                    ));
                    break 'pair;
                }
            }
        }
        let Some(mapped) = mapped else {
            return Err(GeometryError::UnsupportedIntersection);
        };
        push_geometry(&mut overlaps, mapped)?;
        covered[index] = true;
        covered[index + 1] = true;
    }
    // Inside the first domain, every cut is a second-arc endpoint. If both
    // neighboring intervals are covered, that endpoint is the second seam:
    // joining the ranges would lose which subarc each chart interval represents.
    let mut points = Vec::new();
    for (value, covered) in boundaries.iter().zip(covered) {
        if covered {
            continue;
        }
        let point = first.evaluate_real(value)?;
        for visit in visits(second, &point)? {
            push_geometry(
                &mut points,
                CurveCurvePoint {
                    first: value.clone().into(),
                    second: visit,
                    point: point.clone().into(),
                },
            )?;
        }
    }
    Ok(match (points.is_empty(), overlaps.len()) {
        (true, 0) => CurveCurveIntersection::None,
        (false, 0) => CurveCurveIntersection::Points(points),
        (true, 1) => CurveCurveIntersection::Overlap(overlaps.pop().expect("one overlap")),
        _ => CurveCurveIntersection::Components { points, overlaps },
    })
}

/// Two tensor-image curves on exactly the same tensor. The tensor is injective
/// wherever these generated curves were admitted, so spatial incidence is UV
/// incidence of the sources: Hypercurve's complete planar result maps through
/// both source charts. Curves on different tensors stay typed.
fn intersect_tensor_images(
    first_curve: &Curve3,
    first: &TensorCurve3,
    second_curve: &Curve3,
    second: &TensorCurve3,
) -> GeometryResult<CurveCurveIntersection> {
    if !first.surface.has_same_tensor_definition(&second.surface)? {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let view = |image: &TensorCurve3| -> GeometryResult<PlanarView> {
        let scale = (Real::one() / &image.source_scale).map_err(GeometryError::Numeric)?;
        Ok(PlanarView {
            curve: image.source.clone(),
            offset: -&image.source_offset * &scale,
            scale,
        })
    };
    intersect_planar_views(first_curve, &view(first)?, second_curve, &view(second)?)
}

/// Maps Hypercurve's complete planar intersection of two planar views back to
/// both spatial charts.
fn intersect_planar_views(
    first: &Curve3,
    a: &PlanarView,
    second: &Curve3,
    b: &PlanarView,
) -> GeometryResult<CurveCurveIntersection> {
    let intersection = a.curve.intersect_curve(&b.curve)?;
    crate::error::require_complete_intersection(&intersection)?;
    let spatial = |view: &PlanarView, parameter: &hypercurve::CurveParameter2| {
        Parameter::from_curve(parameter)?.affine_image(&view.scale, &view.offset)
    };
    let mut overlaps = Vec::new();
    for overlap in intersection.overlaps() {
        if !overlap.includes_start() || !overlap.includes_end() {
            return Err(GeometryError::UnsupportedIntersection);
        }
        push_geometry(&mut overlaps, CurveCurveOverlap::planar(overlap, a, b)?)?;
    }
    if !intersection.parameter_components().is_empty() {
        // Collapsed-span components need a point/range pairing not yet exposed.
        return Err(GeometryError::UnsupportedIntersection);
    }
    let mut points = Vec::new();
    'contact: for contact in intersection.contacts() {
        let t = spatial(a, &contact.first().parameter()?)?;
        let s = spatial(b, &contact.second().parameter()?)?;
        if !first.domain().contains(&t)? || !second.domain().contains(&s)? {
            continue;
        }
        for overlap in &overlaps {
            if overlap.second_range().contains(&s)?
                && let Some(paired) = overlap.second_parameter(&t)?
                && paired.compare(&s)? == Ordering::Equal
            {
                continue 'contact;
            }
        }
        push_geometry(
            &mut points,
            CurveCurvePoint {
                point: first.point_at(&t)?,
                first: t,
                second: s,
            },
        )?;
    }
    sort_by_first(&mut points)?;
    Ok(match (points.is_empty(), overlaps.len()) {
        (true, 0) => CurveCurveIntersection::None,
        (false, 0) => CurveCurveIntersection::Points(points),
        (true, 1) => CurveCurveIntersection::Overlap(overlaps.pop().expect("one overlap")),
        _ => CurveCurveIntersection::Components { points, overlaps },
    })
}

/// A circular or elliptic arc against a rational Bézier or NURBS curve. A
/// coplanar curve's contacts are the complete roots of the exact Bernstein
/// numerator `ry^2 a^2 + rx^2 b^2 - rx^2 ry^2 W^2`, with `a, b` its weighted
/// in-plane coordinates; otherwise the curve's complete plane contacts are
/// checked on the arc. Arc angles come from exact point location, which needs
/// scalar contact coordinates; selected contacts without them stay typed.
fn intersect_conic_rational(
    arc_curve: &Curve3,
    arc: &EllipseArc3,
    curve: &Curve3,
) -> GeometryResult<CurveCurveIntersection> {
    let net = rational_net(curve).expect("caller checked a rational net");
    let normal = arc.x.cross(&arc.y);
    let mut coplanar = true;
    for control in net.controls {
        if order(&normal.dot(&(control - &arc.center)), &Real::zero())? != Ordering::Equal {
            coplanar = false;
            break;
        }
    }
    // Collect in source order before deciding any visits. Keep one
    // numerator per contributing span, even when it has many roots.
    let groups = if coplanar {
        let mut groups = Vec::new();
        let spans = rational_span::spans(curve)?.expect("caller checked a rational net");
        let rx2 = &arc.x_radius * &arc.x_radius;
        let ry2 = &arc.y_radius * &arc.y_radius;
        for rational_span::Span {
            controls,
            start,
            length,
        } in spans
        {
            let coordinate = |axis: &Vector3| -> GeometryResult<Vec<Real>> {
                let mut row = reserved_geometry_buffer(controls.len())?;
                row.extend(controls.iter().map(|p| {
                    &axis[0] * (&p.x - &arc.center.x * &p.w)
                        + &axis[1] * (&p.y - &arc.center.y * &p.w)
                        + &axis[2] * (&p.z - &arc.center.z * &p.w)
                }));
                Ok(row)
            };
            let (a, b) = (coordinate(&arc.x)?, coordinate(&arc.y)?);
            let mut w = reserved_geometry_buffer(controls.len())?;
            w.extend(controls.iter().map(|p| p.w.clone()));
            let mut numerator = bernstein_product(&a, &a)?;
            let bb = bernstein_product(&b, &b)?;
            let ww = bernstein_product(&w, &w)?;
            for (i, aa) in numerator.iter_mut().enumerate() {
                *aa = &ry2 * &*aa + &rx2 * &bb[i] - &rx2 * &ry2 * &ww[i];
            }
            let mut zero = true;
            for coefficient in &numerator {
                if order(coefficient, &Real::zero())? != Ordering::Equal {
                    zero = false;
                    break;
                }
            }
            if zero {
                // The curve lies along the conic: an overlap not yet mapped.
                return Err(GeometryError::UnsupportedIntersection);
            }
            let roots = curve_implicit::roots(copy_slice(&numerator)?)?;
            if !roots.is_empty() {
                let parameters = collect_geometry(
                    roots
                        .into_iter()
                        .map(|(local, _)| local.affine_image(&length, &start)),
                )?;
                push_geometry(&mut groups, (parameters, Some((numerator, start, length))))?;
            }
        }
        groups
    } else {
        let plane = Surface::plane(arc.center.clone(), arc.x.clone(), arc.y.clone())?;
        match plane.intersect_curve(curve)? {
            CurveSurfaceIntersection::None => return Ok(CurveCurveIntersection::None),
            CurveSurfaceIntersection::Points(points) => {
                let mut parameters = reserved_geometry_buffer(points.len())?;
                parameters.extend(points.into_iter().map(|point| point.parameter));
                geometry_vec([(parameters, None)])?
            }
            _ => return Err(GeometryError::UnsupportedIntersection),
        }
    };
    let mut points = Vec::new();
    let mut seen: Vec<Parameter> = Vec::new();
    for (parameters, source) in groups {
        'contact: for parameter in parameters {
            if !curve.domain().contains(&parameter)? {
                continue;
            }
            for previous in &seen {
                if previous.compare(&parameter)? == Ordering::Equal {
                    continue 'contact;
                }
            }
            push_geometry(&mut seen, parameter.clone())?;
            let mut parameter = parameter;
            let mut point = curve.point_at(&parameter)?;
            if point.try_coordinates().is_none() {
                // A selected contact: certify an exact radical parameter among the
                // numerator's exact root candidates, by exact comparison.
                let Some((numerator, start, length)) = &source else {
                    return Err(GeometryError::UnsupportedIntersection);
                };
                let certified = certify_conic_parameter(numerator, start, length, &parameter)?;
                point = curve.point_at(&certified)?;
                parameter = certified;
            }
            let Some(coordinates) = point.try_coordinates() else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            // A coplanar contact is an exact root of the conic's own equation, so
            // only its angle and the arc's domain remain to be decided.
            let location = if source.is_some() {
                location::locate_ellipse_arc_parameters_on_conic(arc_curve, arc, coordinates)?
            } else {
                arc_curve.parameters_of(coordinates)?
            };
            let visits = match location {
                CurveParameterLocation::None => continue,
                CurveParameterLocation::Parameters(visits) => visits,
                CurveParameterLocation::EntireDomain | CurveParameterLocation::Components(_) => {
                    return Err(GeometryError::UnsupportedIntersection);
                }
            };
            for visit in visits {
                push_geometry(
                    &mut points,
                    CurveCurvePoint {
                        first: visit,
                        second: parameter.clone(),
                        point: point.clone(),
                    },
                )?;
            }
        }
    }
    sort_by_first(&mut points)?;
    Ok(if points.is_empty() {
        CurveCurveIntersection::None
    } else {
        CurveCurveIntersection::Points(points)
    })
}

/// Two conic arcs, at least one elliptic. The first conic's whole ellipse is
/// covered exactly by four rational quadratic quarter spans: with unit axes
/// `X, Y`, the quarter `(rx (1 - t^2) X + 2 ry t Y) / (1 + t^2)` has controls
/// `rx X, rx X + ry Y, ry Y` (about the center) and weights `1, 1, 2`, and
/// the other quarters rotate it. Each span is intersected with the second
/// arc by the exact conic/rational route, and contacts are located on the
/// first arc from their scalar points; quarter joints are merged exactly.
fn intersect_conic_pair(
    first_curve: &Curve3,
    first: &EllipseArc3,
    second_curve: &Curve3,
    second: &EllipseArc3,
) -> GeometryResult<CurveCurveIntersection> {
    let along_x = first.x.clone() * &first.x_radius;
    let along_y = first.y.clone() * &first.y_radius;
    let directions = [
        along_x.clone(),
        along_y.clone(),
        -along_x.clone(),
        -along_y.clone(),
    ];
    let mut points: Vec<CurveCurvePoint> = Vec::new();
    for quarter in 0..4 {
        let start = &directions[quarter];
        let end = &directions[(quarter + 1) % 4];
        let span = Curve3::rational_bezier(
            geometry_vec([
                first.center.clone() + start.clone(),
                first.center.clone() + start.clone() + end.clone(),
                first.center.clone() + end.clone(),
            ])?,
            geometry_vec([Real::one(), Real::one(), Real::from(2)])?,
        )?;
        let CurveCurveIntersection::Points(contacts) =
            intersect_conic_rational(second_curve, second, &span)?
        else {
            continue;
        };
        for contact in contacts {
            let Some(coordinates) = contact.point.try_coordinates() else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            let visits = match first_curve.parameters_of(coordinates)? {
                CurveParameterLocation::None => continue,
                CurveParameterLocation::Parameters(visits) => visits,
                CurveParameterLocation::EntireDomain | CurveParameterLocation::Components(_) => {
                    return Err(GeometryError::UnsupportedIntersection);
                }
            };
            'visit: for visit in visits {
                for existing in &points {
                    if existing.first.compare(&visit)? == Ordering::Equal
                        && existing.second.compare(&contact.first)? == Ordering::Equal
                    {
                        continue 'visit;
                    }
                }
                push_geometry(
                    &mut points,
                    CurveCurvePoint {
                        first: visit,
                        second: contact.first.clone(),
                        point: contact.point.clone(),
                    },
                )?;
            }
        }
    }
    sort_by_first(&mut points)?;
    Ok(if points.is_empty() {
        CurveCurveIntersection::None
    } else {
        CurveCurveIntersection::Points(points)
    })
}

/// Certify a scalar view of one selected conic contact. Map each local
/// proposal into the source span before comparison. Failure to match
/// leaves the contact unsupported. Propagate invalid inputs and resource
/// refusals. Keep the recovery workspace off the ordinary contact path.
#[inline(never)]
fn certify_conic_parameter(
    numerator: &[Real],
    start: &Real,
    length: &Real,
    selected: &Parameter,
) -> GeometryResult<Parameter> {
    let local =
        root_candidates::first_proved_equal(bernstein_root_candidates(numerator)?, |local| {
            Parameter::from_real(local.clone())
                .affine_image(length, start)?
                .compare(selected)
        })?
        .ok_or(GeometryError::UnsupportedIntersection)?;
    Parameter::from_real(local).affine_image(length, start)
}

/// Propose represented local parameters for a conic contact numerator. The
/// caller must prove equality with the selected contact before using a candidate.
/// Refused coefficient storage stops the search before root proposals.
fn bernstein_root_candidates(numerator: &[Real]) -> GeometryResult<Vec<Real>> {
    let polynomial = bernstein_power_series(numerator)?;
    root_candidates::exact_root_candidates(&polynomial)
}

#[cfg(test)]
/// Contact ordering at the boundary between certified incidence and publication.
mod tests {
    use super::*;

    /// The circle and ellipse contact polynomial −5t⁴+118t²−5 has
    /// squared roots (59 ± 24√6)/5. Only the smaller positive root lies
    /// on the quarter span. Refuse the power series, quadratic roots
    /// and lifted roots separately, then compare against the isolated contact on [0,1].
    #[test]
    fn conic_candidate_storage_retry() {
        let numerator = [
            (-5).into(),
            (-5).into(),
            (Real::from(44) / Real::from(3)).unwrap(),
            54.into(),
            108.into(),
        ];
        let run = || bernstein_root_candidates(&numerator);
        for skip in 0..3 {
            assert_eq!(
                crate::reservation::with_refused_reservation::<Real, _>(skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            );
        }
        let roots = run().unwrap();
        assert_eq!(roots.len(), 4);
        let selected = super::super::curve_implicit::roots(numerator.to_vec()).unwrap();
        assert_eq!(selected.len(), 1);
        let matched = root_candidates::first_proved_equal(roots, |root| {
            selected[0].0.compare(&Parameter::from_real(root.clone()))
        })
        .unwrap()
        .unwrap();
        let expected = ((Real::from(59) - Real::from(24) * Real::from(6).sqrt().unwrap())
            / Real::from(5))
        .unwrap()
        .sqrt()
        .unwrap();
        assert_eq!(order(&matched, &expected).unwrap(), Ordering::Equal);
        // A nonunit span maps its local root to 1+2t before comparison.
        let start = Real::one();
        let length = Real::from(2);
        let mapped = selected[0].0.affine_image(&length, &start).unwrap();
        let certify = || certify_conic_parameter(&numerator, &start, &length, &mapped);
        assert_eq!(
            crate::reservation::with_refused_reservation::<Real, _>(1, certify).unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
        let parameter = certify().unwrap();
        assert_eq!(parameter.compare(&mapped).unwrap(), Ordering::Equal);
        assert_eq!(
            order(parameter.try_real().unwrap(), &(start + length * expected)).unwrap(),
            Ordering::Equal
        );
    }

    /// Degree elevation of 72t - 18 preserves its single root at one quarter.
    #[test]
    fn elevated_conic_contact_numerator_preserves_the_quarter_root() {
        let numerator: Vec<_> = (0..=72).map(|i| Real::from(i - 18)).collect();
        let roots = bernstein_root_candidates(&numerator).unwrap();
        assert_eq!(roots, vec![(Real::one() / Real::from(4)).unwrap()]);
    }

    /// The second chart's two represented values cannot be strictly ordered
    /// within the predicate envelope. Swapping operands requires that order.
    #[test]
    fn swapped_contacts_propagate_the_unresolved_parameter_order() {
        let enclosure = Real::pi().certified_rational_interval(-2048).unwrap();
        let midpoint = ((Real::new(enclosure[0].clone()) + Real::new(enclosure[1].clone()))
            / Real::from(2))
        .unwrap();
        let first = Parameter::from(Real::pi());
        let second = Parameter::from(midpoint);
        let expected = first.compare(&second).unwrap_err();
        assert!(matches!(
            expected,
            GeometryError::PredicateUnresolved { .. }
        ));
        let contact = |t, u| CurveCurvePoint {
            first: Parameter::from(Real::from(t)),
            second: u,
            point: Point3::origin().into(),
        };
        let points = vec![contact(0_i32, first), contact(1_i32, second)];
        for relation in [
            CurveCurveIntersection::Points(points.clone()),
            CurveCurveIntersection::Components {
                points,
                overlaps: vec![CurveCurveOverlap::affine(
                    ParameterRange::unit(),
                    ParameterRange::unit(),
                    Real::one(),
                    Real::zero(),
                )],
            },
        ] {
            assert_eq!(swap(relation).unwrap_err(), expected);
        }
    }

    /// Exchanging a mixed result keeps both allocations and the inverse
    /// chart. Reorder isolated visits by the new first parameter.
    #[test]
    fn contact_storage_swap() {
        let points: Vec<_> = [(2, 4), (3, 3)]
            .map(|(t, u)| CurveCurvePoint {
                first: Parameter::from(Real::from(t)),
                second: Parameter::from(Real::from(u)),
                point: Point3::origin().into(),
            })
            .into();
        let overlaps = vec![CurveCurveOverlap::affine(
            ParameterRange::unit(),
            ParameterRange::new(Real::from(4).into(), Real::from(6).into()).unwrap(),
            Real::from(-2),
            Real::from(6),
        )];
        let pointers = (points.as_ptr(), overlaps.as_ptr());
        let result = CurveCurveIntersection::Components { points, overlaps };
        let CurveCurveIntersection::Components { points, overlaps } = swap(result).unwrap() else {
            panic!("missing components")
        };
        assert_eq!((points.as_ptr(), overlaps.as_ptr()), pointers);
        assert_eq!(points.len(), 2);
        for (point, (u, t)) in points.iter().zip([(3, 3), (4, 2)]) {
            assert_eq!(
                point.first.compare(&Real::from(u).into()).unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                point.second.compare(&Real::from(t).into()).unwrap(),
                Ordering::Equal
            );
        }
        let start = Parameter::from(Real::from(4));
        let paired = overlaps[0].second_parameter(&start).unwrap().unwrap();
        assert_eq!(
            paired.compare(&Real::one().into()).unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            overlaps[0]
                .first_parameter(&paired)
                .unwrap()
                .unwrap()
                .compare(&start)
                .unwrap(),
            Ordering::Equal
        );
    }
}
