//! Complete polynomial pullbacks and checked spatial images of plane sections.

use super::*;
use hypercurve::RationalMap2;
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_topology::BivariateCurveDomain;

/// A positive-weight tensor lies in the convex hull of its controls.
/// Strictly one-sided heights exclude the plane and all-zero heights
/// put the whole second operand on it. Mixed or undecided signs and
/// zeros on an otherwise one-sided hull need a separate proof.
pub(super) fn hull_section(
    plane: &PlaneSurface,
    controls: &[Vec<HomogeneousPoint3>],
) -> Option<SurfaceSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    let mut signs = [false; 3];
    for row in controls {
        for point in row {
            let displacement = Vector3::new([
                &point.x - &plane.origin.x * &point.w,
                &point.y - &plane.origin.y * &point.w,
                &point.z - &plane.origin.z * &point.w,
            ]);
            let Ok(order) = decided_order(compare_reals(
                &normal.dot(&displacement),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            )) else {
                return None;
            };
            let index = match order {
                Ordering::Less => 0,
                Ordering::Equal => 1,
                Ordering::Greater => 2,
            };
            signs[index] = true;
            if signs[0] && signs[2] {
                return None;
            }
        }
    }
    if signs == [true, false, false] || signs == [false, false, true] {
        return Some(SurfaceSurfaceIntersection::None);
    }
    if signs == [false, true, false] {
        return Some(SurfaceSurfaceIntersection::ContainedSurface(
            SurfaceIntersectionOperand::Second,
        ));
    }
    None
}

/// Section a positive-weight patch by an unbounded plane. Strict one-sided
/// control heights prove emptiness. Otherwise isolate the full pullback zero
/// set and certify a chart before publishing spatial points and curves.
/// A curve can retain its tensor chart when its plane pcurve is unavailable.
/// Check the patch copies and reserve one result per UV branch, including
/// those assembled later without a plane pcurve.
pub(super) fn intersect(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if let Some(section) = hull_section(plane, surface.homogeneous_controls()?) {
        return Ok(section);
    }
    let (equation, map) = pullback(plane, surface)?;
    let mut zero = true;
    for coefficient in equation.coefficients.iter().flatten() {
        if decided_order(compare_reals(
            coefficient,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
        {
            zero = false;
            break;
        }
    }
    if zero {
        return Ok(SurfaceSurfaceIntersection::ContainedSurface(
            SurfaceIntersectionOperand::Second,
        ));
    }
    // Complete zeros on the unit square, including vertical components as
    // exact chords u = r (or swapped-chart branches).
    let set = super::implicit_tensor::unit_square_zeros(&equation)?;
    if set.curves.is_empty() && set.points.is_empty() {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    let rectangle = resolve_planar_classification(hypercurve::Aabb2::from_points(&[
        CurvePoint2::new(Real::zero(), Real::zero()),
        CurvePoint2::new(Real::one(), Real::one()),
    ]))?;
    // UV topology alone does not rule out distinct parameter points with the
    // same spatial image. An injective plane projection certifies the whole
    // rectangle and gives planar images; otherwise an injective
    // coordinate-plane projection still certifies the tensor itself.
    let plane_injective = implicit_tensor::certify_projection(&map, &rectangle)?;
    if !plane_injective {
        let [x, y, z, weight] =
            surface_point::tensor_coefficients(surface.homogeneous_controls()?)?;
        super::implicit_tensor::certify_injective_tensor([&x, &y, &z], &weight)?;
    }
    let tensor = Surface::rational_bezier(
        tensor::copy_net(&surface.control_points)?,
        tensor::copy_net(&surface.weights)?,
    )?;
    let mut curves = reserved_geometry_buffer(set.curves.len())?;
    let mut unmapped = Vec::new();
    for uv in &set.curves {
        let chord = matches!(uv.geometry(), Some(hypercurve::CurveGeometry2::Line(_)));
        if let Some((axis, constant)) = iso_line(uv)?
            && (chord || (!plane_injective && constant.exact_rational_ref().is_some()))
        {
            // Native chords and rational constant charts keep the cheap
            // exact iso-curve projection. Other selected constants use the
            // source-preserving map below, retaining the field relations
            // needed to re-establish their complete image after replay.
            let iso_curve = tensor.iso_curve(axis, &constant)?;
            let CurveGeometry3::RationalBezier(bezier) = &iso_curve.data.geometry else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            let controls = bezier.homogeneous_controls()?;
            let mut projected_points = reserved_geometry_buffer(controls.len())?;
            let mut weights = reserved_geometry_buffer(controls.len())?;
            for control in controls {
                let w = control.w.clone();
                let point = Point3::new(
                    (&control.x / &w).map_err(GeometryError::Numeric)?,
                    (&control.y / &w).map_err(GeometryError::Numeric)?,
                    (&control.z / &w).map_err(GeometryError::Numeric)?,
                );
                let flat = project_point_to_plane_frame(&plane.origin, &plane.u, &plane.v, &point)?;
                projected_points.push(CurvePoint2::new(flat.x, flat.y));
                weights.push(w);
            }
            let projected = Curve2::try_from(hypercurve::RationalBezier2::try_new(
                projected_points,
                weights,
            )?)?;
            let section = if chord {
                // A chord has no polynomial branch: the native iso-curve and
                // its iso segment replay as an iso image.
                SurfaceIntersectionCurve::from_certified_exact_pcurves(
                    iso_curve,
                    projected,
                    uv.clone(),
                )?
            } else {
                // A branch keeps its selected graph and repeated-factor
                // multiplicity as the tensor pcurve; the spatial curve is its
                // tensor image, the same parameterization as the iso-curve.
                let curve = Curve3::from_tensor_image(TensorCurve3 {
                    surface: tensor.clone(),
                    source: uv.clone(),
                    source_scale: Real::one(),
                    source_offset: Real::zero(),
                })?;
                let mut section = SurfaceIntersectionCurve::from_certified_exact_pcurves(
                    curve,
                    projected,
                    uv.clone(),
                )?;
                section.polynomial_contact_exponent = uv
                    .polynomial_branch()
                    .map(|branch| branch.defining_exponent());
                section
            };
            curves.push(section);
            continue;
        }
        if !plane_injective && uv.polynomial_branch().is_none() {
            crate::reservation::push_geometry(&mut unmapped, uv.clone())?;
            continue;
        }
        let projected = uv.rational_image(&map)?;
        let curve = if plane_injective {
            lift_projected_section(plane, &projected)?
        } else {
            // Injectivity of the tensor has already been certified. Its
            // restriction to the selected pullback zero set lies in this
            // plane, so projection and plane lift agree on the whole curve.
            // The plane map may fold elsewhere in the UV rectangle; retain
            // the tensor as spatial authority without claiming that this
            // rational map is an injective two-dimensional chart.
            Curve3::from_tensor_image(TensorCurve3 {
                surface: tensor.clone(),
                source: uv.clone(),
                source_scale: Real::one(),
                source_offset: Real::zero(),
            })?
        };
        let mut section =
            SurfaceIntersectionCurve::from_certified_exact_pcurves(curve, projected, uv.clone())?;
        section.polynomial_contact_exponent = uv
            .polynomial_branch()
            .map(|branch| branch.defining_exponent());
        curves.push(section);
    }
    if !unmapped.is_empty() {
        // Other source families whose rational plane images are not yet
        // admitted retain their tensor definitions and explicit unavailable
        // plane pcurves rather than fitted substitutes.
        let zeros = super::implicit_tensor::UnitSquareZeros {
            curves: unmapped,
            points: Vec::new(),
        };
        match super::implicit_tensor::tensor_image_sections(
            &tensor,
            &zeros,
            SurfaceIntersectionOperand::Second,
        )? {
            SurfaceSurfaceIntersection::Curve(curve) => curves.push(*curve),
            SurfaceSurfaceIntersection::Curves(more) => curves.extend(more),
            _ => return Err(GeometryError::UnsupportedIntersection),
        }
    }
    assemble_sections(plane, &map, &set.points, curves)
}

/// Lift isolated UV selections into the cutting plane and retain every curve
/// component alongside them in the dimension-appropriate public result.
fn assemble_sections(
    plane: &PlaneSurface,
    map: &RationalMap2,
    isolated: &[hypercurve::CurvePoint2],
    curves: Vec<SurfaceIntersectionCurve>,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let plane = Surface::plane(plane.origin.clone(), plane.u.clone(), plane.v.clone())?;
    let points = crate::reservation::collect_geometry(
        isolated
            .iter()
            .map(|uv| plane.point_at(&uv.rational_image(map)?)),
    )?;
    Ok(SurfaceSurfaceIntersection::from_points_and_traces(
        points, curves,
    ))
}

/// Lift a projected branch without rebasing its parameter. The section's
/// pcurves and spatial curve all consume the same original graph coordinate.
fn lift_projected_section(plane: &PlaneSurface, projected: &Curve2) -> GeometryResult<Curve3> {
    Curve3::from_planar_image(PlanarCurve3 {
        source: projected.clone(),
        origin: plane.origin.clone(),
        u: plane.u.clone(),
        v: plane.v.clone(),
        source_scale: Real::one(),
        source_offset: Real::zero(),
    })
}

/// Section one clamped NURBS cell with the plane as first operand.
/// After the hull test, use the original knot rectangle for both projection
/// and zero isolation. Whole-chart injectivity makes distinct UV components
/// distinct spatial images. Keep the selected branch and its multiplicity
/// in the two pcurves. A refused output table discards the whole section.
pub(super) fn intersect_nurbs_span(
    plane: &PlaneSurface,
    surface: &NurbsSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let domain = BivariateCurveDomain {
        first: [
            surface.u_knots[surface.u_degree].clone(),
            surface.u_knots[surface.u_degree + 1].clone(),
        ],
        second: [
            surface.v_knots[surface.v_degree].clone(),
            surface.v_knots[surface.v_degree + 1].clone(),
        ],
    };
    let coefficients =
        surface_point::nurbs_span_coefficients(surface, surface.u_degree, surface.v_degree)?;
    let (equation, map) = plane_pullback(plane, coefficients)?;
    let rectangle = hypercurve::Aabb2::new_unchecked(
        CurvePoint2::new(domain.first[0].clone(), domain.second[0].clone()),
        CurvePoint2::new(domain.first[1].clone(), domain.second[1].clone()),
    );
    if !implicit_tensor::certify_projection(&map, &rectangle)? {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let set = match implicit_tensor::decompose_rectangle(&equation, &domain) {
        // A zero polynomial has no finite curve decomposition. Here its
        // exact zero set is the whole bounded patch, including its edges.
        Err(GeometryError::PolynomialTopology(
            hypersolve::bivariate_topology::BivariateTopologyError::ZeroPolynomial,
        )) => {
            return Ok(SurfaceSurfaceIntersection::ContainedSurface(
                SurfaceIntersectionOperand::Second,
            ));
        }
        other => other?,
    };
    let mut curves = reserved_geometry_buffer(set.curves().len())?;
    for uv in set.curves() {
        curves.push(projected_polynomial_section(plane, &map, uv)?);
    }
    assemble_sections(plane, &map, set.isolated_points(), curves)
}

/// Retain the same selected graph coordinate in both pcurves and its spatial image.
/// The caller certifies injectivity of the projected branch.
fn projected_polynomial_section(
    plane: &PlaneSurface,
    map: &RationalMap2,
    uv: &Curve2,
) -> GeometryResult<SurfaceIntersectionCurve> {
    let projected = uv.rational_image(map)?;
    let curve = lift_projected_section(plane, &projected)?;
    let mut section =
        SurfaceIntersectionCurve::from_certified_exact_pcurves(curve, projected, uv.clone())?;
    section.polynomial_contact_exponent = uv
        .polynomial_branch()
        .map(|branch| branch.defining_exponent());
    Ok(section)
}

/// Locate one positive-width knot cell containing the entire ordered interval.
/// The left endpoint selects its right-hand span. Clamped splines in this kernel
/// are continuous across interior knots, so the upper endpoint may lie on a seam.
fn covering_span(
    surface: &NurbsSurface,
    axis: TensorAxis,
    bounds: &[Real; 2],
) -> GeometryResult<Option<usize>> {
    let (knots, spans) = surface.knot_spans(axis);
    let span = match find_raw_span(&bounds[0], spans.start, spans.end, knots) {
        Ok(span) => span,
        Err(GeometryError::InvalidParameterDomain) => return Ok(None),
        Err(error) => return Err(error),
    };
    let upper = decided_order(compare_reals(
        &bounds[1],
        &knots[span + 1],
        crate::STRICT_PREDICATES,
    ))?;
    Ok((upper != Ordering::Greater).then_some(span))
}

/// Recover a nonmaterialized contact of the translated profile. The exact plane
/// contains the nonzero ruling direction, so each profile root gives an injective
/// straight branch across the complete ruling interval. The selected parameter
/// enclosure locates the native cell, and its pullback keeps the factor order.
pub(super) fn selected_nurbs_ruling(
    plane: &PlaneSurface,
    surface: &NurbsSurface,
    axis: TensorAxis,
    contact: &Parameter,
) -> GeometryResult<Option<SurfaceIntersectionCurve>> {
    let parameter = contact.curve_parameter();
    let Some((lo, hi)) = parameter.scalar_bounds() else {
        return Ok(None);
    };
    if decided_order(compare_reals(lo, hi, crate::STRICT_PREDICATES))? != Ordering::Less {
        return Ok(None);
    }
    let bounds = [lo.clone(), hi.clone()];
    let Some(span) = covering_span(surface, axis, &bounds)? else {
        return Ok(None);
    };
    let (_, ruling_axis) = axis.exchange_if_v(TensorAxis::U, TensorAxis::V);
    let (other, ruling_spans) = surface.knot_spans(ruling_axis);
    // The translation recognizer certifies one noncollapsed linear span across the profile.
    let across = [
        other[ruling_spans.start].clone(),
        other[ruling_spans.end].clone(),
    ];
    let (u_span, v_span) = axis.exchange_if_v(span, ruling_spans.start);
    let (first, second) = axis.exchange_if_v(bounds, across);
    let domain = BivariateCurveDomain { first, second };
    let (equation, map) = plane_pullback(
        plane,
        surface_point::nurbs_span_coefficients(surface, u_span, v_span)?,
    )?;
    let set = implicit_tensor::decompose_rectangle(&equation, &domain)?;
    // The enclosure contains the input root. If it contains another branch
    // too, establish identity against the selected profile coordinate.
    let uv = match set.curves() {
        [only] if set.isolated_points().is_empty() => only,
        alternatives => {
            let (x, y) = axis.exchange_if_v(1, 0);
            let mut selected = None;
            for uv in alternatives {
                let position = uv
                    .start()
                    .affine_form(x.into(), y.into(), Real::zero())
                    .parameter()?;
                if position.compare(parameter)? == Ordering::Equal {
                    if selected.is_some() {
                        return Ok(None);
                    }
                    selected = Some(uv);
                }
            }
            let Some(uv) = selected else { return Ok(None) };
            uv
        }
    };
    let mut section = projected_polynomial_section(plane, &map, uv)?;
    let (knots, spans) = surface.knot_spans(axis);
    for index in [span, span + 1] {
        if index > spans.start
            && index < spans.end
            && contact.compare(&knots[index].clone().into())? == Ordering::Equal
        {
            section.polynomial_contact_exponent = None;
        }
    }
    Ok(Some(section))
}

/// Return the homogeneous plane-incidence polynomial and the tensor-to-plane
/// projection with its original shared denominator. Lifting the projection is
/// an identity on the selected zero set. A failed plane-frame solve propagates.
pub(super) fn pullback(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
) -> GeometryResult<(BivariatePolynomial, RationalMap2)> {
    plane_pullback(
        plane,
        surface_point::tensor_coefficients(surface.homogeneous_controls()?)?,
    )
}

/// Form the signed plane numerator and the mapping into the exact plane frame
/// from X, Y, Z, W expressed in one common parameter chart. Refused
/// copies stop the construction before either result is published.
fn plane_pullback(
    plane: &PlaneSurface,
    [x, y, z, weight]: [BivariatePolynomial; 4],
) -> GeometryResult<(BivariatePolynomial, RationalMap2)> {
    let normal = plane.u.cross(&plane.v);
    let displaced = tensor::displaced_coordinates([&x, &y, &z], &weight, &plane.origin)?;
    let linear = |direction: &Vector3| tensor::projection(&displaced, direction);
    let equation = linear(&normal)?;
    // Reuse the plane-frame owner to obtain the exact dual basis. On the
    // pullback zero set, lifting these projected coordinates equals the
    // original homogeneous surface image, not an approximation of it.
    let origin = Point3::origin();
    let basis = [Vector3::x(), Vector3::y(), Vector3::z()]
        .map(|axis| project_point_to_plane_frame(&origin, &plane.u, &plane.v, &Point3::from(axis)));
    let [a, b, c] = basis;
    let [a, b, c] = [a?, b?, c?];
    let plane_x = linear(&Vector3::new([a.x, b.x, c.x]))?;
    let plane_y = linear(&Vector3::new([a.y, b.y, c.y]))?;
    let map = RationalMap2::new([plane_x, plane_y], weight);
    Ok((equation, map))
}

impl Surface {
    /// Re-establishes a retained tensor section's complete image on a plane.
    /// The selected UV branch must divide the plane pullback; projecting that
    /// same branch and lifting it then agrees with the tensor throughout it.
    pub(crate) fn certifies_tensor_section_image(
        &self,
        curve: &Curve3,
        pcurve: &Curve2,
        scale: &Real,
        offset: &Real,
    ) -> GeometryResult<bool> {
        let SurfaceGeometry::Plane(plane) = &self.data.geometry else {
            return Ok(false);
        };
        let CurveGeometry3::TensorImage(image) = &curve.data.geometry else {
            return Ok(false);
        };
        let SurfaceGeometry::RationalBezier(tensor) = &image.surface.data.geometry else {
            return Ok(false);
        };
        let Some(branch) = image.source.polynomial_branch() else {
            return Ok(false);
        };
        let (equation, map) = pullback(plane, tensor)?;
        if super::planar_image::optional_chart(branch.certify_polynomial_identity(&equation))?
            .is_none()
        {
            return Ok(false);
        }
        let actual = PlanarCurve3 {
            source: image.source.rational_image(&map)?,
            origin: plane.origin.clone(),
            u: plane.u.clone(),
            v: plane.v.clone(),
            source_scale: image.source_scale.clone(),
            source_offset: image.source_offset.clone(),
        };
        let inverse = (Real::one() / scale).map_err(GeometryError::Numeric)?;
        let expected = PlanarCurve3 {
            source: pcurve.clone(),
            source_scale: inverse.clone(),
            source_offset: -offset * inverse,
            ..actual.clone()
        };
        actual.parameterization_equals(&expected)
    }

    /// Verify that a planar spatial curve and its tensor pcurve agree over the
    /// whole selected branch with the supplied affine parameter correspondence.
    /// The certificate includes containment in the closed native parameter rectangle.
    /// A point outside that chart returns a domain error. Unsupported maps
    /// and unequal parameterizations can decline this certificate.
    pub(crate) fn certifies_polynomial_section_image(
        &self,
        curve: &Curve3,
        pcurve: &Curve2,
        scale: &Real,
        offset: &Real,
    ) -> GeometryResult<bool> {
        let CurveGeometry3::PlanarImage(image) = &curve.data.geometry else {
            return Ok(false);
        };
        let Some(branch) = pcurve.polynomial_branch() else {
            return Ok(false);
        };
        if !branch.rational_maps().is_empty() {
            return Ok(false);
        }
        if let Some(transform) = branch.image_transform() {
            // A native axis exchange maps the topology rectangle (v,u)
            // into the surface rectangle (u,v). Check the entire preimage.
            let equals = |value: &Real, expected: i32| {
                value.exact_rational_normal_form()
                    == Real::from(expected).exact_rational_normal_form()
            };
            let (a, b, c, d, x, y) = transform.affine_components();
            if ![a, b, c, d, x, y]
                .into_iter()
                .zip([0, 1, 1, 0, 0, 0])
                .all(|(value, expected)| equals(value, expected))
            {
                return Ok(false);
            }
            let domain = branch.topology().domain();
            for (axis, bounds) in [
                (self.domain().u(), &domain.second),
                (self.domain().v(), &domain.first),
            ] {
                for bound in bounds {
                    if !surface_axis_contains(axis, bound)? {
                        return Ok(false);
                    }
                }
            }
        }
        let plane = PlaneSurface {
            origin: image.origin.clone(),
            u: image.u.clone(),
            v: image.v.clone(),
        };
        let (equation, map) = match &self.data.geometry {
            SurfaceGeometry::RationalBezier(surface) => pullback(&plane, surface)?,
            SurfaceGeometry::Nurbs(surface) if surface.is_single_span() => plane_pullback(
                &plane,
                surface_point::nurbs_span_coefficients(
                    surface,
                    surface.u_degree,
                    surface.v_degree,
                )?,
            )?,
            SurfaceGeometry::Nurbs(surface) => {
                let domain = branch.topology().domain();
                let (u, v) = if branch.image_transform().is_some() {
                    (&domain.second, &domain.first)
                } else {
                    (&domain.first, &domain.second)
                };
                let Some(u_span) = covering_span(surface, TensorAxis::U, u)? else {
                    return Ok(false);
                };
                let Some(v_span) = covering_span(surface, TensorAxis::V, v)? else {
                    return Ok(false);
                };
                plane_pullback(
                    &plane,
                    surface_point::nurbs_span_coefficients(surface, u_span, v_span)?,
                )?
            }
            _ => return Ok(false),
        };
        if super::planar_image::optional_chart(branch.certify_polynomial_identity(&equation))?
            .is_none()
        {
            return Ok(false);
        }
        let source = pcurve.rational_image(&map)?;
        let inverse = (Real::one() / scale).map_err(GeometryError::Numeric)?;
        let expected = PlanarCurve3 {
            source,
            origin: image.origin.clone(),
            u: image.u.clone(),
            v: image.v.clone(),
            source_scale: inverse.clone(),
            source_offset: -offset * inverse,
        };
        if !image.parameterization_equals(&expected)? {
            return Ok(false);
        }
        // The exchanged rectangle was checked above. An unmapped graph still
        // needs a whole-branch containment check in its authored chart.
        if branch.image_transform().is_some() {
            return Ok(true);
        }
        if self.kind() == SurfaceKind::Nurbs {
            self.validate_tensor_pcurve_domain(pcurve)?;
        } else {
            self.validate_native_tensor_branch(pcurve, branch)?;
        }
        Ok(true)
    }

    /// Certify a complete pcurve in a tensor’s closed native parameter rectangle.
    /// A conservative hull crossing a side requires an actual curve-member
    /// witness or an exact containment proof. Propagate undecided predicates.
    pub(crate) fn validate_tensor_pcurve_domain(&self, pcurve: &Curve2) -> GeometryResult<()> {
        let (SurfaceParameterDomain::Closed(u), SurfaceParameterDomain::Closed(v)) =
            (self.domain().u(), self.domain().v())
        else {
            return Err(GeometryError::UnsupportedImageSurface);
        };
        let chart = hypercurve::Aabb2::new_unchecked(
            CurvePoint2::new(
                u.represented_start()?.clone(),
                v.represented_start()?.clone(),
            ),
            CurvePoint2::new(u.represented_end()?.clone(), v.represented_end()?.clone()),
        );
        match pcurve.box_containment(&chart) {
            Ok(hypercurve::CurveBoxContainment2::Contained) => Ok(()),
            Ok(hypercurve::CurveBoxContainment2::Escapes(_)) => {
                Err(GeometryError::SurfaceParameterOutsideDomain)
            }
            Err(hypercurve::ExactCurveError::Blocked(blocker))
                if blocker.reason() == hypercurve::UncertaintyReason::Unsupported
                    && self.kind() == SurfaceKind::RationalBezier
                    && let Some(branch) = pcurve.polynomial_branch()
                    && branch.image_transform().is_none()
                    && branch.rational_maps().is_empty() =>
            {
                self.validate_native_tensor_branch(pcurve, branch)
            }
            Err(error) => Err(error.into()),
        }
    }

    /// Check an unmapped graph whose native parameter is its first UV coordinate.
    /// A containing topology rectangle proves admission immediately. Otherwise
    /// isolate the projection events of the graph equation on the unit square.
    /// Between those events the selected branch cannot cross a horizontal bound.
    /// Its endpoints check any partially traversed slabs and bound its first
    /// coordinate. Check one certified interior fiber of every full slab.
    fn validate_native_tensor_branch(
        &self,
        pcurve: &Curve2,
        branch: &hypercurve::PolynomialCurveBranch2,
    ) -> GeometryResult<()> {
        use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};
        let topology = branch.topology();
        let domain = topology.domain();
        let fits_axis =
            |axis: &SurfaceParameterDomain, interval: &[Real; 2]| -> GeometryResult<bool> {
                Ok(surface_axis_contains(axis, &interval[0])?
                    && surface_axis_contains(axis, &interval[1])?)
            };
        if fits_axis(&self.data.domain.u, &domain.first)?
            && fits_axis(&self.data.domain.v, &domain.second)?
        {
            return Ok(());
        }
        self.validate_selected_uv(&pcurve.start())?;
        self.validate_selected_uv(&pcurve.end())?;
        let unit = BivariateCurveDomain {
            first: [Real::zero(), Real::one()],
            second: [Real::zero(), Real::one()],
        };
        let partition =
            decompose_bivariate_curve(topology.graph_equation(), &unit, topology.config())
                .map_err(GeometryError::PolynomialTopology)?;
        let range = pcurve.parameter_domain();
        for slab in partition.slabs() {
            let sample = slab.sample().clone().into();
            if range.start().compare(&sample)? == Ordering::Less
                && range.end().compare(&sample)? == Ordering::Greater
            {
                self.validate_selected_uv(&pcurve.point_at(&sample)?)?;
            }
        }
        Ok(())
    }
}

impl SurfaceIntersectionCurve {
    /// Multiplicity of the selected factor in the polynomial pullback equation.
    ///
    /// At a regular interior point of the factor, away from other factors,
    /// the sign of the residual across the arc changes for odd multiplicity
    /// and stays the same for even multiplicity. At a crossing or a singular
    /// endpoint, the local contact order can differ from the factor exponent.
    ///
    /// On a translated tensor patch, a plane parallel to the rulings gives the
    /// order of the isolated profile root within one rational span. A ruling
    /// at an interior NURBS knot can have different one-sided equations and
    /// returns `None` on this path. A plane cutting across the rulings gives
    /// exponent one. Other constructors can leave the exponent unavailable.
    /// Restriction, reversal and operand exchange preserve the evidence.
    /// Re-intersecting the native patch re-establishes the profile order.
    pub const fn polynomial_contact_exponent(&self) -> Option<usize> {
        self.polynomial_contact_exponent
    }
}

#[cfg(test)]
/// Whole-arc domain checks for native and transformed section charts.
mod chart_domain_tests {
    use super::*;
    use hypercurve::PolynomialCurveSet2;
    use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};

    /// X=u−2, Y=v+3 with the supplied Bernstein heights on a shifted knot rectangle.
    fn biquadratic_graph(height: impl Fn(i32, i32) -> i32) -> (Surface, Surface) {
        let points = [0, 1, 2].map(|j: i32| {
            [0, 1, 2]
                .map(|i: i32| Point3::new(i.into(), j.into(), height(i, j).into()))
                .to_vec()
        });
        let patch = Surface::nurbs(
            2,
            2,
            points.to_vec(),
            vec![vec![Real::one(); 3]; 3],
            [2, 2, 2, 4, 4, 4].map(Real::from).to_vec(),
            [-3, -3, -3, -1, -1, -1].map(Real::from).to_vec(),
        )
        .unwrap();
        let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        (plane, patch)
    }

    /// Bypass the control hull to exercise a zero residual discovered
    /// during polynomial decomposition. Every point of this chart lies
    /// on the plane, including the four boundaries.
    #[test]
    fn zero_span_pullback_contains_the_patch() {
        let (plane, patch) = biquadratic_graph(|_, _| 0);
        let SurfaceGeometry::Plane(plane) = &plane.data.geometry else {
            unreachable!()
        };
        let SurfaceGeometry::Nurbs(span) = &patch.data.geometry else {
            unreachable!()
        };
        assert!(matches!(
            intersect_nurbs_span(plane, span).unwrap(),
            SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second)
        ));
    }

    /// Refuse the four-branch output table for Z=(u−3)(v+2) after decomposition.
    /// The same operands must recover all four half-branches without approximation.
    #[test]
    fn crossing_span_output_storage() {
        let (plane, patch) = biquadratic_graph(|i, j| (i - 1) * (j - 1));
        let run = || plane.intersect_surface(&patch);
        let denied =
            crate::reservation::with_refused_layout::<SurfaceIntersectionCurve, _>(Some(4), 0, run)
                .unwrap_err();
        assert_eq!(
            denied,
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
        assert!(denied.is_resource_failure());
        assert!(!denied.allows_alternative_proof());
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            #[cfg(feature = "dispatch-trace")]
            let run = || {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let answer = dispatch_trace::with_recording(run);
                let trace = dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count("hypercurve", "point-polynomial-sign", "dispatch"),
                    24
                );
                assert_eq!(
                    trace.path_count(
                        "hypercurve",
                        "algebraic-parameter-sign",
                        "retained-interval-sign"
                    ),
                    22
                );
                assert_eq!(trace.correlation_summary().approximation_events, 0);
                answer
            };
            let answer = hypercurve::evaluate_under(policy, run)
                .certified()
                .unwrap()
                .unwrap();
            let SurfaceSurfaceIntersection::Curves(branches) = answer else {
                panic!("four transverse half-branches");
            };
            assert_eq!(branches.len(), 4);
            assert!(
                branches
                    .iter()
                    .all(|b| b.polynomial_contact_exponent() == Some(1))
            );
        }
    }

    /// A selected branch in a taller topology box can leave the unit patch in
    /// its interior. A contained branch from the same box must still certify.
    #[test]
    fn native_polynomial_section_checks_the_whole_selected_branch() {
        let surface = Surface::rational_bezier(
            [0, 1]
                .map(|y| {
                    [0, 1]
                        .map(|x| Point3::new(x.into(), y.into(), 0.into()))
                        .to_vec()
                })
                .to_vec(),
            vec![vec![Real::one(); 2]; 2],
        )
        .unwrap();
        let SurfaceGeometry::RationalBezier(patch) = &surface.data.geometry else {
            unreachable!()
        };
        let plane = PlaneSurface {
            origin: Point3::origin(),
            u: Vector3::x(),
            v: Vector3::y(),
        };
        let (_, map) = pullback(&plane, patch).unwrap();
        let spatial_image = |uv: &Curve2| {
            Curve3::from_planar_image(PlanarCurve3 {
                source: uv.rational_image(&map).unwrap(),
                origin: plane.origin.clone(),
                u: plane.u.clone(),
                v: plane.v.clone(),
                source_scale: Real::one(),
                source_offset: Real::zero(),
            })
            .unwrap()
        };
        let check_edge = |uv: &Curve2, direction| {
            // Exercise the modeling entry point, including the pcurve's
            // correspondence with the edge in the plane and the tensor chart.
            let spatial = spatial_image(uv);
            let domain = spatial.domain().clone();
            let mut builder = crate::ModelBuilder::new();
            let a = builder
                .vertex(spatial.point_at(domain.start()).unwrap())
                .unwrap();
            let b = builder
                .vertex(spatial.point_at(domain.end()).unwrap())
                .unwrap();
            let source = builder.curve(spatial).unwrap();
            let edge = builder.edge(&a, &b, &source, domain).unwrap();
            let tensor = builder.surface(surface.clone()).unwrap();
            let flat = builder.pcurve(Pcurve::new(uv.clone())).unwrap();
            builder.validate_edge_image(
                &edge,
                direction,
                &flat,
                crate::ParameterCorrespondence::identity(),
                &tensor,
            )
        };
        let half = (Real::one() / Real::from(2)).unwrap();
        let quarter = (Real::one() / Real::from(4)).unwrap();
        // The quadratics k u(1-u) peak at u=1/2. The quartic 12u(1-u)^3
        // exceeds one at u=1/4 even though its midpoint height is only 3/4.
        for (coefficients, inside, maximum_at) in [
            (vec![4, -4], true, &half),
            (vec![8, -8], false, &half),
            (vec![12, -36, 36, -12], false, &quarter),
        ] {
            let mut rows = vec![vec![Real::zero(), Real::one()]];
            rows.extend(coefficients.iter().map(|k: &i32| vec![Real::from(-k)]));
            let topology = decompose_bivariate_curve(
                &BivariatePolynomial::new(rows),
                &BivariateCurveDomain {
                    first: [0.into(), 1.into()],
                    second: [(-1).into(), 3.into()],
                },
                Default::default(),
            )
            .unwrap();
            let set = PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
            let [uv] = set.curves() else {
                panic!("one graph")
            };
            for endpoint in [uv.start(), uv.end()] {
                surface.point_at(&endpoint).unwrap();
            }
            let maximum = uv.point_at(&maximum_at.clone().into()).unwrap();
            if inside {
                surface.point_at(&maximum).unwrap();
            } else {
                assert!(matches!(
                    surface.point_at(&maximum),
                    Err(GeometryError::SurfaceParameterOutsideDomain)
                ));
            }
            let result = check_edge(uv, crate::Direction::Forward);
            let lift = Curve3::tensor_image(surface.clone(), uv.clone());
            if inside {
                lift.unwrap();
            } else {
                assert_eq!(
                    lift.unwrap_err(),
                    GeometryError::SurfaceParameterOutsideDomain
                );
            }
            if inside {
                result.unwrap();
            } else {
                assert_eq!(
                    result,
                    Err(crate::BuildError::Geometry(
                        GeometryError::SurfaceParameterOutsideDomain
                    ))
                );
            }
            // On the final 1/16 of the parameter interval all three graphs
            // lie in the patch, including when their traversal is reversed.
            let lower = (Real::from(15) / Real::from(16)).unwrap();
            let trim = uv.subcurve(lower.into(), Real::one().into()).unwrap();
            for (path, direction) in [
                (trim.clone(), crate::Direction::Forward),
                (trim.reversed().unwrap(), crate::Direction::Reversed),
            ] {
                check_edge(&path, direction).unwrap();
                assert!(
                    surface
                        .certifies_polynomial_section_image(
                            &spatial_image(&path),
                            &path,
                            &Real::one(),
                            &Real::zero()
                        )
                        .unwrap()
                );
            }
        }
    }

    /// Matching endpoints in the cutting plane cannot extend a flat cell's
    /// polynomial identity across a second cell with a bowed interior.
    #[test]
    fn polynomial_section_cannot_extrapolate_across_a_nurbs_knot() {
        let half = (Real::one() / Real::from(2)).unwrap();
        let quarter = &half * &half;
        let rows = [0, 1]
            .map(|v| {
                [
                    Real::zero(),
                    quarter.clone(),
                    half.clone(),
                    &half + &quarter,
                    Real::one(),
                ]
                .into_iter()
                .zip([0, 0, 0, 1, 0])
                .map(|(x, z)| Point3::new(x, v.into(), z.into()))
                .collect()
            })
            .to_vec();
        let patch = Surface::nurbs(
            2,
            1,
            rows,
            vec![vec![Real::one(); 5]; 2],
            vec![
                0.into(),
                0.into(),
                0.into(),
                half.clone(),
                half.clone(),
                1.into(),
                1.into(),
                1.into(),
            ],
            vec![0.into(), 0.into(), 1.into(), 1.into()],
        )
        .unwrap();
        let equation = BivariatePolynomial::new(vec![vec![-&half, Real::one()]]);
        let domain = BivariateCurveDomain {
            first: [0.into(), 1.into()],
            second: [0.into(), 1.into()],
        };
        let set = implicit_tensor::decompose_rectangle(&equation, &domain).unwrap();
        let [uv] = set.curves() else {
            panic!("one horizontal graph")
        };
        let plane = PlaneSurface {
            origin: Point3::origin(),
            u: Vector3::x(),
            v: Vector3::y(),
        };
        // Build the forged image with the first cell's map. Its plane
        // equation really does vanish there, including on the extrapolation.
        let SurfaceGeometry::Nurbs(spline) = &patch.data.geometry else {
            unreachable!()
        };
        let (flat, map) = plane_pullback(
            &plane,
            surface_point::nurbs_span_coefficients(spline, 2, 1).unwrap(),
        )
        .unwrap();
        assert!(
            uv.polynomial_branch()
                .unwrap()
                .certify_polynomial_identity(&flat)
                .is_decided()
        );
        let actual = lift_projected_section(&plane, &uv.rational_image(&map).unwrap()).unwrap();
        for t in [Real::zero(), Real::one()] {
            let point = uv.point_at(&t.clone().into()).unwrap();
            assert!(
                patch
                    .point_at(&point)
                    .unwrap()
                    .coincides_with(&actual.point_at(&t.into()).unwrap())
                    .unwrap()
            );
        }
        let interior = uv.point_at(&(&half + &quarter).into()).unwrap();
        assert_eq!(
            patch
                .point_at(&interior)
                .unwrap()
                .compare_linear_form(&Vector3::z(), &half)
                .unwrap(),
            Ordering::Equal
        );
        assert!(
            !patch
                .certifies_polynomial_section_image(&actual, uv, &Real::one(), &Real::zero())
                .unwrap()
        );
    }

    /// Translation moves the interior beyond the patch while both ends stay admissible.
    #[test]
    fn mapped_polynomial_section_cannot_skip_surface_domain() {
        let surface = Surface::rational_bezier(
            vec![
                vec![
                    Point3::new(0.into(), 0.into(), 0.into()),
                    Point3::new(1.into(), 0.into(), 0.into()),
                ],
                vec![
                    Point3::new(0.into(), 1.into(), 0.into()),
                    Point3::new(1.into(), 1.into(), 0.into()),
                ],
            ],
            vec![vec![Real::one(); 2]; 2],
        )
        .unwrap();
        // v=4u(1-u) lies in the unit square. Translation keeps both endpoints
        // inside but moves its interior above v=1. The planar polynomial
        // identity alone cannot certify this bounded surface image.
        let equation = BivariatePolynomial::new(vec![
            vec![0.into(), 1.into()],
            vec![(-4).into()],
            vec![4.into()],
        ]);
        let topology = decompose_bivariate_curve(
            &equation,
            &BivariateCurveDomain {
                first: [0.into(), 1.into()],
                second: [0.into(), 2.into()],
            },
            Default::default(),
        )
        .unwrap();
        let set = PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
        assert_eq!(set.curves().len(), 1);
        let half = (Real::one() / Real::from(2)).unwrap();
        let translation = hypercurve::Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            0.into(),
            half.clone(),
        )
        .unwrap();
        let pcurve = set.curves()[0].transform_similarity(&translation).unwrap();
        for endpoint in [pcurve.start(), pcurve.end()] {
            surface.point_at(&endpoint).unwrap();
        }
        let middle = pcurve.point_at(&half.into()).unwrap();
        assert!(matches!(
            surface.point_at(&middle),
            Err(GeometryError::SurfaceParameterOutsideDomain)
        ));
        let curve = Curve3::from_planar_image(PlanarCurve3 {
            source: pcurve.clone(),
            origin: Point3::origin(),
            u: Vector3::x(),
            v: Vector3::y(),
            source_scale: Real::one(),
            source_offset: Real::zero(),
        })
        .unwrap();
        assert!(
            !surface
                .certifies_polynomial_section_image(&curve, &pcurve, &Real::one(), &Real::zero())
                .unwrap()
        );
    }
}

/// Whether a unit-square zero component is a whole iso-line with a scalar
/// constant, traversed in increasing parameter over `[0, 1]`: a vertical
/// chord `u = r` (varying `v`), or a polynomial branch whose defining
/// equation depends on `v` alone (`v = c`, varying `u`), including an
/// axis exchange with the same native parameter law. Other charts return `None`.
pub(super) fn iso_line(uv: &Curve2) -> GeometryResult<Option<(SurfaceIsoAxis, Real)>> {
    let Some(chart) = iso_line_with_range(uv, true)? else {
        return Ok(None);
    };
    // This constructor uses the source parameter as the native iso parameter.
    // Other affine charts remain available to the retained-image consumer.
    if decided_order(compare_reals(
        &chart.scale,
        &Real::one(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
        || decided_order(compare_reals(
            &chart.offset,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
    {
        return Ok(None);
    }
    Ok(Some((chart.axis, chart.constant)))
}

/// Exact law for an iso-line: the varying tensor coordinate is
/// `offset + scale * source_parameter` and the other is `constant`.
pub(super) struct IsoLineChart {
    /// Tensor parameter that varies along the source chart.
    pub(super) axis: SurfaceIsoAxis,
    /// Fixed value of the other tensor coordinate.
    pub(super) constant: Real,
    /// Signed factor mapping the source parameter to the varying coordinate.
    pub(super) scale: Real,
    /// Translation applied after the source parameter is scaled.
    pub(super) offset: Real,
}

/// Recognizes native unit vertical lines and constant-ordinate polynomial
/// branches, including axis-aligned similarities and axis exchange. Rational
/// maps and non-axis-aligned images decline this proof. For a polynomial
/// branch the mapped constant must match the selected coordinate exactly.
/// Invalid comparisons and refused candidate storage propagate.
pub(super) fn iso_line_with_range(
    uv: &Curve2,
    whole: bool,
) -> GeometryResult<Option<IsoLineChart>> {
    let unit = |value: &Real, expected: &Real| -> GeometryResult<bool> {
        Ok(
            decided_order(compare_reals(value, expected, crate::STRICT_PREDICATES))?
                == Ordering::Equal,
        )
    };
    if let Some(hypercurve::CurveGeometry2::Line(chord)) = uv.geometry() {
        let (start, end) = (chord.start(), chord.end());
        if unit(start.x(), end.x())?
            && unit(start.y(), &Real::zero())?
            && unit(end.y(), &Real::one())?
        {
            return Ok(Some(IsoLineChart {
                axis: SurfaceIsoAxis::V,
                constant: start.x().clone(),
                scale: Real::one(),
                offset: Real::zero(),
            }));
        }
        return Ok(None);
    }
    let Some(branch) = uv.polynomial_branch() else {
        return Ok(None);
    };
    if !branch.rational_maps().is_empty() {
        return Ok(None);
    }
    let equation = branch.topology().geometric_equation();
    for row in equation.coefficients.iter().skip(1) {
        for coefficient in row {
            if !unit(coefficient, &Real::zero())? {
                return Ok(None);
            }
        }
    }
    if whole {
        let (start, end) = uv.parameter_endpoints();
        let (Some(start), Some(end)) = (start.scalar(), end.scalar()) else {
            return Ok(None);
        };
        if !unit(start, &Real::zero())? || !unit(end, &Real::one())? {
            return Ok(None);
        }
    }
    let identity = hypercurve::Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::zero(),
        Real::zero(),
    )?;
    let (a, b, c, d, x, y) = branch
        .image_transform()
        .unwrap_or(&identity)
        .affine_components();
    let (
        axis,
        varying_scale,
        varying_constant,
        varying_offset,
        constant_scale,
        constant_offset,
        selected_axis,
    ) = if unit(c, &Real::zero())? {
        (
            SurfaceIsoAxis::U,
            a,
            b,
            x,
            d,
            y,
            (Real::zero(), Real::one()),
        )
    } else if unit(a, &Real::zero())? {
        (
            SurfaceIsoAxis::V,
            c,
            d,
            y,
            b,
            x,
            (Real::one(), Real::zero()),
        )
    } else {
        return Ok(None);
    };
    // Similarities are nonsingular. The constant-coordinate coefficient is
    // nonzero, so equality here selects the original root uniquely as well.
    let selected = uv.point_at(uv.parameter_domain().start())?.affine_form(
        selected_axis.0,
        selected_axis.1,
        Real::zero(),
    );
    let Some(base_constant) = super::root_candidates::first_proved_equal(
        super::root_candidates::exact_root_candidates(&equation.coefficients[0])?,
        |candidate| Ok(selected.compare_to_real(&(constant_scale * candidate + constant_offset))?),
    )?
    else {
        return Ok(None);
    };
    Ok(Some(IsoLineChart {
        axis,
        constant: constant_scale * &base_constant + constant_offset,
        scale: varying_scale.clone(),
        offset: varying_constant * base_constant + varying_offset,
    }))
}

#[cfg(test)]
/// Replay of a tensor/plane image with a mapped and trimmed source branch.
mod replay_proof_tests {
    use super::*;

    /// Build an exact bivariate polynomial from ascending rows of integer coefficients.
    fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
        BivariatePolynomial::new(
            rows.iter()
                .map(|row| row.iter().copied().map(Real::from).collect())
                .collect(),
        )
    }

    /// Reject a displaced plane, a changed chart and an image that agrees only at the endpoints.
    #[test]
    fn tensor_plane_agreement_checks_mapped_branches_and_complete_images() {
        use hypersolve::bivariate_topology::{
            BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
        };
        let topology = decompose_bivariate_curve(
            &polynomial(&[&[0, 1], &[], &[-1]]),
            &BivariateCurveDomain {
                first: [0.into(), 1.into()],
                second: [0.into(), 1.into()],
            },
            BivariateTopologyConfig::default(),
        )
        .unwrap();
        let set = hypercurve::PolynomialCurveSet2::from_topology(
            topology,
            hypersolve::AlgebraicFiberRootIsolationConfig::default(),
        )
        .unwrap();
        // The retained swap sends (t,t^2) to UV=(t^2,t).
        let source = set.curves()[0]
            .rational_image(&RationalMap2::new(
                [polynomial(&[&[0, 1]]), polynomial(&[&[], &[1]])],
                polynomial(&[&[1]]),
            ))
            .unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        // S(u,v)=(u,v,u-v^2): every mapped source point lies in z=0.
        // Tensor control rows are v, with u across each row.
        let tensor = Surface::rational_bezier(
            vec![
                vec![Point3::origin(), Point3::new(1.into(), 0.into(), 1.into())],
                vec![
                    Point3::new(0.into(), half.clone(), 0.into()),
                    Point3::new(1.into(), half.clone(), 1.into()),
                ],
                vec![
                    Point3::new(0.into(), 1.into(), (-1).into()),
                    Point3::new(1.into(), 1.into(), 0.into()),
                ],
            ],
            vec![vec![Real::one(); 2]; 3],
        )
        .unwrap();
        let curve = Curve3::from_tensor_image(TensorCurve3 {
            surface: tensor,
            source: source.clone(),
            source_scale: half.clone(),
            source_offset: half,
        })
        .unwrap();
        let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        assert!(
            plane
                .certifies_tensor_section_image(&curve, &source, &2.into(), &(-1).into())
                .unwrap()
        );
        assert!(
            !plane
                .certifies_tensor_section_image(&curve, &source, &1.into(), &0.into())
                .unwrap()
        );
        let displaced = Surface::plane(
            Point3::new(0.into(), 0.into(), 1.into()),
            Vector3::x(),
            Vector3::y(),
        )
        .unwrap();
        assert!(
            !displaced
                .certifies_tensor_section_image(&curve, &source, &2.into(), &(-1).into())
                .unwrap()
        );
        // Endpoint agreement does not prove the interior: (X,Y+X-X^2).
        let wrong = source
            .rational_image(&RationalMap2::new(
                [
                    polynomial(&[&[], &[1]]),
                    polynomial(&[&[0, 1], &[1], &[-1]]),
                ],
                polynomial(&[&[1]]),
            ))
            .unwrap();
        assert!(source.start().coincides_with(&wrong.start()).unwrap());
        assert!(source.end().coincides_with(&wrong.end()).unwrap());
        assert!(
            !plane
                .certifies_tensor_section_image(&curve, &wrong, &2.into(), &(-1).into())
                .unwrap()
        );
    }
}
