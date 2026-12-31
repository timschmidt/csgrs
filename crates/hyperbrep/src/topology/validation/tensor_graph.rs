//! Certify a closed shell between a planar base and a rational Bézier
//! graph, possibly clipped by planar caps. A failed sufficient proof
//! leaves other validation paths available. Refused proof storage
//! stops admission before a certificate can be published.

use crate::SurfaceSurfaceIntersection;
use crate::reservation::{collect_geometry, push_geometry, reserved_geometry_buffer};
use crate::topology::*;

impl ArenaModelBuilder {
    /// A closed shell of rational Bézier top faces on one tensor, one planar
    /// base face with its outer and inner wires, planar walls parallel to the
    /// base’s inward normal `d`, and optional planar caps parallel to the base.
    /// The tensor must project injectively and lie above the base in the
    /// profile interior. Its zero-height section can meet the profile boundary.
    ///
    /// Require each cap strictly above the base and every top facing
    /// along `d`, including a single tensor spanning the base directly.
    /// The projection Jacobian has constant nonzero sign. Together with
    /// closed oriented incidence and vertical walls, this makes the top
    /// regions tile the base. A vertical line over the profile interior
    /// leaves through one top, establishing positive enclosed volume
    /// even when all boundary vertices lie on the base. For an inward
    /// orientation check, interpret every face in reverse. Only forward
    /// certificates may be published for an exterior shell.
    ///
    /// Preserve shell order within both face lists and wire order in each
    /// profile. A cap owns its own paths in its own chart. Failure while
    /// building either hole list drops the unfinished proof and propagates
    /// the build error, even if another plane could serve as a base.
    pub(in crate::topology) fn certified_tensor_graph_shell(
        &self,
        shell: ShellId,
        orientation: Orientation,
    ) -> Result<Option<CertifiedTensorGraphShell>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let mut tensors = Vec::new();
        let mut planes = Vec::new();
        for face_id in faces {
            let face = self.face_ref(*face_id)?;
            match self.surface_ref(face.surface)?.kind() {
                SurfaceKind::RationalBezier => push_geometry(&mut tensors, *face_id)?,
                SurfaceKind::Plane => push_geometry(&mut planes, *face_id)?,
                _ => return Ok(None),
            }
        }
        let Some(first) = tensors.first() else {
            return Ok(None);
        };
        let top_surface = self.surface_ref(self.face_ref(*first)?.surface)?.clone();
        for face_id in &tensors[1..] {
            let surface = self.surface_ref(self.face_ref(*face_id)?.surface)?;
            if !top_surface.same_rational_tensor(surface)? {
                return Ok(None);
            }
        }
        let zero = Real::zero();
        let order = |value: &Real| {
            decided_model_order(compare_reals(value, &zero, crate::STRICT_PREDICATES))
        };
        for base_id in &planes {
            let base = self.face_ref(*base_id)?;
            let Some(outer) = base.outer() else {
                continue;
            };

            let SurfaceExactData::Plane { origin, u, v } =
                self.surface_ref(base.surface)?.exact_data()
            else {
                continue;
            };
            // The base's outward normal points away from the material.
            let normal = u.cross(&v);
            let direction = if base.orientation == orientation {
                -normal.clone()
            } else {
                normal.clone()
            };
            let determinant = u.dot(&v.cross(&direction));
            let mut admissible = true;
            let mut caps = Vec::new();
            for other_id in &planes {
                if other_id == base_id {
                    continue;
                }
                let other = self.face_ref(*other_id)?;
                let SurfaceExactData::Plane {
                    origin: cap_origin,
                    u: cap_u,
                    v: cap_v,
                } = self.surface_ref(other.surface)?.exact_data()
                else {
                    admissible = false;
                    break;
                };
                let other_normal = cap_u.cross(&cap_v);
                if order(&other_normal.dot(&direction))? == std::cmp::Ordering::Equal {
                    // A wall parallel to `d`.
                    continue;
                }
                // Otherwise a cap: parallel to the base, facing along `d`,
                // strictly above the base. Retain its inner wires below.
                let parallel = other_normal.cross(&normal);
                let outward = if other.orientation == orientation {
                    other_normal
                } else {
                    -other_normal
                };
                let height = ((&cap_origin - &origin).dot(&u.cross(&v)) / &determinant)
                    .map_err(GeometryError::Numeric)?;
                let Some(cap_outer) = other.outer() else {
                    admissible = false;
                    break;
                };
                if order(&parallel.dot(&parallel))? != std::cmp::Ordering::Equal
                    || order(&outward.dot(&direction))? != std::cmp::Ordering::Greater
                    || order(&height)? != std::cmp::Ordering::Greater
                {
                    admissible = false;
                    break;
                }
                push_geometry(
                    &mut caps,
                    CertifiedGraphCap {
                        origin: cap_origin,
                        u: cap_u,
                        v: cap_v,
                        height,
                        boundary: self.build_wire_curve_path(cap_outer)?,
                        holes: collect_geometry(
                            other
                                .inner()
                                .iter()
                                .map(|wire| self.build_wire_curve_path(*wire)),
                        )?,
                    },
                )?;
            }
            if !admissible {
                continue;
            }
            let base_surface = self.surface_ref(base.surface)?.clone();
            let profile = self.build_wire_curve_path(outer)?;
            let profile_holes = collect_geometry(
                base.inner()
                    .iter()
                    .map(|wire| self.build_wire_curve_path(*wire)),
            )?;
            if !top_surface.certify_tensor_graph(&origin, &u, &v, &direction)?
                // The profile-only certificate fixes the tensor's sign over the
                // whole base profile, so caps (each certified above the base)
                // do not affect it.
                && !(top_above_base_on_profile(
                        &base_surface,
                        &top_surface,
                        (&origin, &u, &v, &direction),
                        &profile,
                        &profile_holes,
                    )?)
            {
                continue;
            }
            if !self.tensor_faces_face_along(&tensors, &top_surface, &direction, orientation)? {
                continue;
            }
            return Ok(Some(CertifiedTensorGraphShell {
                origin,
                u,
                v,
                direction,
                profile,
                profile_holes,
                top: top_surface,
                caps,
            }));
        }
        Ok(None)
    }

    /// Whether every tensor face's outward normal points along `direction`.
    /// The graph certificate requires a nonsingular projection Jacobian on
    /// the closed square, so the patch centre determines its sign. Apply
    /// the face and requested shell orientations to that common normal.
    fn tensor_faces_face_along(
        &self,
        tensors: &[FaceId],
        surface: &Surface,
        direction: &Vector3,
        orientation: Orientation,
    ) -> Result<bool, BuildError> {
        let half = (Real::one() / Real::from(2)).map_err(GeometryError::Numeric)?;
        let normal = match surface.normal_at(&CurvePoint2::new(half.clone(), half).into()) {
            Ok(normal) => normal,
            Err(GeometryError::SingularSurfaceParameter) => return Ok(false),
            Err(error) => return Err(error.into()),
        };
        let sign = normal.compare_linear_form(direction, &Real::zero())?;
        if sign == std::cmp::Ordering::Equal {
            return Ok(false);
        }
        for face_id in tensors {
            let along = if self.face_ref(*face_id)?.orientation == orientation {
                sign
            } else {
                sign.reverse()
            };
            if along != std::cmp::Ordering::Greater {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

/// Whether a tensor with a certified injective base projection lies on or
/// above the base plane over the whole base profile, without requiring it
/// above the plane over the entire patch. Its height above the plane is zero
/// exactly on the complete plane/tensor section. Each connected section
/// curve must lie on the boundary or entirely outside the material. Search
/// the recovered vertex box on a finite grid for an interior sign witness.
/// Failure to find a witness declines this sufficient certificate.
/// Replay the borrowed boundary in outer-then-hole order for each section.
/// Reserve storage for partial overlaps as they appear and for at most
/// one recovered start per outer edge. Propagate exhaustion from either
/// row, from section construction and from the planar predicates.
fn top_above_base_on_profile(
    base: &Surface,
    top: &Surface,
    frame: (&Point3, &Vector3, &Vector3, &Vector3),
    profile: &CurvePath2,
    holes: &[CurvePath2],
) -> Result<bool, BuildError> {
    let (origin, u, v, direction) = frame;
    let boundary_curves = std::iter::once(profile)
        .chain(holes)
        .flat_map(|path| path.curves());
    if !top.certify_tensor_projection(origin, u, v, direction)? {
        return Ok(false);
    }
    let intersection = match base.intersect_surface(top) {
        Ok(intersection) => intersection,
        Err(error) if error.is_resource_failure() => return Err(error.into()),
        Err(_) => return Ok(false),
    };
    let sections = match &intersection {
        SurfaceSurfaceIntersection::None => &[][..],
        SurfaceSurfaceIntersection::Curve(curve) => std::slice::from_ref(curve.as_ref()),
        SurfaceSurfaceIntersection::Curves(curves) => curves.as_slice(),
        _ => return Ok(false),
    };
    for section in sections {
        let trace = section
            .pcurve(SurfaceIntersectionOperand::First)
            .materialize()?
            .curve()
            .clone();
        // Each connected section either runs along the profile boundary, or
        // never meets it and has an outside point, so lies wholly outside.
        let mut on_boundary = false;
        let mut touches = false;
        let mut pieces = Vec::new();
        for boundary in boundary_curves.clone() {
            let Some(relation) = profile_evidence(trace.intersect_curve(boundary))? else {
                return Ok(false);
            };
            if let Some(error) = GeometryError::from_intersection_blockers(&relation) {
                if error.is_resource_failure() {
                    return Err(error.into());
                }
                return Ok(false);
            }
            if let [overlap] = relation.overlaps()
                && relation.contacts().is_empty()
                && overlap.includes_start()
                && overlap.includes_end()
            {
                if covers_whole_domain(overlap.first_range(), &trace)? {
                    on_boundary = true;
                    break;
                }
                push_geometry(&mut pieces, overlap.first_range().clone())?;
            }
            touches |= !relation.is_disjoint();
        }
        if on_boundary || (pieces.len() > 1 && section_tiled_by_boundary(&pieces, &trace)?) {
            continue;
        }
        if touches {
            return Ok(false);
        }
        // Any point of a section that never meets the boundary decides it.
        let outside = |point: &hypercurve::CurvePoint2| -> crate::GeometryResult<bool> {
            Ok(region_location(profile, holes, point)? == Some(ContourPointLocation::Outside))
        };
        if !outside(&trace.start())? {
            let domain = trace.parameter_domain();
            let (Some(lower), Some(upper)) = (domain.start().scalar(), domain.end().scalar())
            else {
                return Ok(false);
            };
            let middle = ((lower + upper) / Real::from(2)).map_err(GeometryError::Numeric)?;
            if !outside(
                &trace
                    .point_at(&middle.into())
                    .map_err(GeometryError::from)?,
            )? {
                return Ok(false);
            }
        }
    }
    // One interior point of the profile fixes the sign.
    // Selected vertices of polynomial boundary pieces are certified in their
    // branch’s source chart when possible. Curved edges can extend past
    // this vertex box, so the grid is only a witness search.
    let mut vertices = reserved_geometry_buffer(profile.curves().len())?;
    for curve in profile.curves() {
        let start = curve.start();
        if let Some(point) = start.coordinates() {
            vertices.push(point.clone());
            continue;
        }
        let original = curve
            .source_restriction()
            .map_or(curve, |(original, _, _)| original);
        if let Some(branch) = original.polynomial_branch()
            && let Some(point) = crate::geometry::certified_branch_point(&start, branch)?
        {
            vertices.push(point);
        }
    }
    if vertices.is_empty() {
        return Ok(false);
    }
    let (mut min_x, mut max_x) = (vertices[0].x().clone(), vertices[0].x().clone());
    let (mut min_y, mut max_y) = (vertices[0].y().clone(), vertices[0].y().clone());
    let less = |a: &Real, b: &Real| -> Result<bool, BuildError> {
        Ok(
            decided_model_order(compare_reals(a, b, crate::STRICT_PREDICATES))?
                == std::cmp::Ordering::Less,
        )
    };
    for point in &vertices[1..] {
        if less(point.x(), &min_x)? {
            min_x = point.x().clone();
        }
        if less(&max_x, point.x())? {
            max_x = point.x().clone();
        }
        if less(point.y(), &min_y)? {
            min_y = point.y().clone();
        }
        if less(&max_y, point.y())? {
            max_y = point.y().clone();
        }
    }
    for denominator in [2_i64, 4, 8] {
        for i in 1..denominator {
            for j in 1..denominator {
                let fraction = |k: i64| {
                    (Real::from(k) / Real::from(denominator)).map_err(GeometryError::Numeric)
                };
                let a = &min_x + (&max_x - &min_x) * fraction(i)?;
                let b = &min_y + (&max_y - &min_y) * fraction(j)?;
                let inside = region_location(
                    profile,
                    holes,
                    &CurvePoint2::new(a.clone(), b.clone()).into(),
                )? == Some(ContourPointLocation::Inside);
                if !inside {
                    continue;
                }
                return Ok(matches!(
                    top.tensor_graph_height_order(frame, &a, &b, &Real::zero())?,
                    Some(std::cmp::Ordering::Less)
                ));
            }
        }
    }
    Ok(false)
}

/// Check whether closed overlaps with separate profile edges tile
/// the entire section. Compare in the section chart, including when
/// the boundary traverses an edge backwards. A gap, duplicate span
/// or ambiguous continuation declines the boundary proof. Failure to
/// store or compare the normalized intervals propagates to the builder.
fn section_tiled_by_boundary(
    pieces: &[hypercurve::CurveParameterRange2],
    trace: &Curve2,
) -> Result<bool, BuildError> {
    let increasing = |range: &hypercurve::CurveParameterRange2| {
        let a = crate::Parameter::from(range.start().clone());
        let b = crate::Parameter::from(range.end().clone());
        Ok::<_, GeometryError>(if a.compare(&b)?.is_gt() {
            (b, a)
        } else {
            (a, b)
        })
    };
    let (start, end) = increasing(trace.parameter_domain())?;
    let mut intervals = collect_geometry(pieces.iter().map(increasing))?;
    exact_intervals_cover_by(&mut intervals, &start, &end, |a, b| {
        Ok(a.compare(b)?.is_eq())
    })
}

/// Whether an overlap range spans the curve's whole parameter domain, by
/// exact comparison of (possibly selected) parameters.
fn covers_whole_domain(
    range: &hypercurve::CurveParameterRange2,
    curve: &hypercurve::Curve2,
) -> Result<bool, BuildError> {
    let domain = curve.parameter_domain();
    let (start, end, lower, upper) = (
        crate::Parameter::from(range.start().clone()),
        crate::Parameter::from(range.end().clone()),
        crate::Parameter::from(domain.start().clone()),
        crate::Parameter::from(domain.end().clone()),
    );
    let equal = |a: &crate::Parameter, b: &crate::Parameter| -> Result<bool, BuildError> {
        Ok(a.compare(b)? == std::cmp::Ordering::Equal)
    };
    Ok((equal(&start, &lower)? && equal(&end, &upper)?)
        || (equal(&start, &upper)? && equal(&end, &lower)?))
}

/// A geometric or predicate blocker can decline a profile witness. Preserve the
/// complete planar operation error when the input is invalid or a resource ran out.
fn profile_evidence<T>(value: hypercurve::ExactCurveResult<T>) -> crate::GeometryResult<Option<T>> {
    match value {
        Ok(value) => Ok(Some(value)),
        Err(hypercurve::ExactCurveError::Blocked(blocker))
            if !blocker.reason().is_resource_failure() =>
        {
            Ok(None)
        }
        Err(error) => Err(error.into()),
    }
}

/// Classify against the exterior loop, then subtract its holes. A nonresource
/// planar blocker declines this witness. Invalid paths and work or storage
/// refusals keep the original operation error.
fn region_location(
    profile: &CurvePath2,
    holes: &[CurvePath2],
    point: &hypercurve::CurvePoint2,
) -> crate::GeometryResult<Option<ContourPointLocation>> {
    let Some(mut location) = profile_evidence(profile.classify_point(point))? else {
        return Ok(None);
    };
    for hole in holes {
        if location == ContourPointLocation::Outside {
            break;
        }
        let Some(inner) = profile_evidence(hole.classify_point(point))? else {
            return Ok(None);
        };
        match inner {
            ContourPointLocation::Inside => location = ContourPointLocation::Outside,
            ContourPointLocation::Boundary => location = ContourPointLocation::Boundary,
            ContourPointLocation::Outside => {}
        }
    }
    Ok(Some(location))
}

#[cfg(test)]
#[path = "../../../tests/support/tensor_bump.rs"]
mod tensor_bump;

#[cfg(test)]
/// Profile-local admission when the base plane cuts the untrimmed tensor.
mod tests {
    use super::tensor_bump::{bump, pi, q};
    use super::*;
    use crate::reservation::with_refused_reservation;

    /// The half-height cut of the bowl gives a disk seam. Intersection
    /// leaves a planar cap with a hole. Difference leaves a hole in the
    /// base instead. Rebuild the same graph after each refused row.
    #[test]
    fn tensor_graph_shell_storage_retry() {
        let body = crate::BodySet::from_solid(bump().solids().next().unwrap());
        let block =
            crate::builder::cuboid(pi(-1, -1, -1), Point3::new(1.into(), 1.into(), q(1, 2)))
                .unwrap();
        for (cut, cap) in [
            (crate::boolean::intersection(&body, &block).unwrap(), true),
            (crate::boolean::difference(&body, &block).unwrap(), false),
        ] {
            let json = cut.model().to_json().unwrap();
            if cap {
                let raw =
                    crate::RawModel::from_json(&json, &crate::ArchiveLimits::default()).unwrap();
                let denied = with_refused_reservation::<CertifiedGraphCap, _>(0, || raw.validate());
                assert!(matches!(
                    denied,
                    Err(crate::PersistenceError::Build(BuildError::Geometry(
                        GeometryError::Numeric(hyperreal::Problem::Exhausted)
                    )))
                ));
            }
            let model = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            let mut builder = ArenaModelBuilder::new();
            let solids = model.append_to_builder(&mut builder).unwrap();
            let [solid] = solids.as_slice() else {
                panic!("one retained solid")
            };
            let shell = builder.solids[solid.index()].outer();
            let run = || builder.certified_tensor_graph_shell(shell, Orientation::Forward);
            let check = |result: Result<Option<CertifiedTensorGraphShell>, BuildError>| {
                assert!(matches!(
                    result,
                    Err(BuildError::Geometry(GeometryError::Numeric(
                        hyperreal::Problem::Exhausted
                    )))
                ));
            };
            check(with_refused_reservation::<FaceId, _>(0, run));
            check(with_refused_reservation::<FaceId, _>(1, run));
            check(with_refused_reservation::<CurvePath2, _>(0, run));
            if cap {
                check(with_refused_reservation::<CertifiedGraphCap, _>(0, run));
            }
            let graph = run().unwrap().unwrap();
            assert_eq!(graph.profile_holes.len(), usize::from(!cap));
            assert_eq!(graph.caps.len(), usize::from(cap));
            if cap {
                assert_eq!(graph.caps[0].holes.len(), 1);
            }
        }
    }

    /// A closed rectangular profile spanning the given x interval and one unit in y.
    fn rectangle(left: i64, right: i64, y: i64) -> CurvePath2 {
        let corners = [(left, y), (right, y), (right, y + 1), (left, y + 1)]
            .map(|(u, v)| CurvePoint2::from_values(u, v));
        let curves = (0..4)
            .map(|i| {
                LineSeg2::try_new(corners[i].clone(), corners[(i + 1) % 4].clone())
                    .unwrap()
                    .try_into()
                    .unwrap()
            })
            .collect();
        CurvePath2::try_new(curves).unwrap()
    }

    /// Closed reversed intervals in arbitrary order may cover a section.
    /// Even a tiny gap or overlap prevents a complete boundary witness.
    #[test]
    fn section_tiling_requires_exact_adjacency() {
        let line = Curve2::try_from(
            LineSeg2::try_new(
                CurvePoint2::from_values(0, 0),
                CurvePoint2::from_values(1, 0),
            )
            .unwrap(),
        )
        .unwrap();
        let range = |a: Real, b: Real| {
            hypercurve::CurveParameterRange2::try_new(a.into(), b.into()).unwrap()
        };
        let half = (Real::one() / Real::from(2)).unwrap();
        let tiny: Real = "1e-60".parse().unwrap();
        let left = range(half.clone(), Real::zero());
        let right = range(half.clone(), Real::one());
        let retry = || section_tiled_by_boundary(&[right.clone(), left.clone()], &line);
        assert!(matches!(
            with_refused_reservation::<(crate::Parameter, crate::Parameter), _>(0, retry),
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
        assert!(retry().unwrap());
        assert!(section_tiled_by_boundary(&[right.clone(), left.clone()], &line).unwrap());
        assert!(!section_tiled_by_boundary(&[left.clone(), left.clone(), right], &line).unwrap());
        for cut in [&half + &tiny, &half - &tiny] {
            assert!(
                !section_tiled_by_boundary(&[left.clone(), range(Real::one(), cut)], &line)
                    .unwrap()
            );
        }
    }

    /// Classifying a quadratic cap needs a root refinement. Preserve the exact
    /// operation error and allow the same point to be classified after retry.
    #[test]
    fn profile_location_preserves_a_denied_root_refinement() {
        let p = CurvePoint2::from_values;
        let cap = CurvePath2::try_new(vec![
            QuadraticBezier2::new(p(0, 0), p(2, 4), p(4, 0))
                .try_into()
                .unwrap(),
            LineSeg2::try_new(p(4, 0), p(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let point = p(2, 1).into();
        let mut observed = None;
        let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
            .evaluate(|| observed = Some(region_location(&cap, &[], &point)));
        assert_eq!(denied.result.unwrap_err().limit(), 0);
        assert!(
            matches!(observed, Some(Err(GeometryError::PlanarCurve(
            hypercurve::ExactCurveError::Blocked(blocker)
        ))) if blocker.reason() == hypercurve::UncertaintyReason::BudgetExhausted
            && blocker.operation() == hypercurve::CurveOperation2::Classification),
            "{observed:?}"
        );
        assert_eq!(
            region_location(&cap, &[], &point),
            Ok(Some(ContourPointLocation::Inside))
        );
    }

    /// An open hole has no filled interior. Preserve the classifier’s
    /// invalid-input error after the exterior loop admits the query.
    #[test]
    fn profile_location_preserves_an_open_hole_error() {
        let outer = rectangle(0, 4, 0);
        let open = CurvePath2::try_new(vec![
            LineSeg2::try_new(
                CurvePoint2::from_values(1, 0),
                CurvePoint2::from_values(3, 1),
            )
            .unwrap()
            .try_into()
            .unwrap(),
        ])
        .unwrap();
        let point = CurvePoint2::new(2.into(), (Real::one() / Real::from(2)).unwrap()).into();
        let error = open.classify_point(&point).unwrap_err();
        assert!(matches!(
            error,
            hypercurve::ExactCurveError::Invalid {
                cause: hypercurve::CurveError::OpenCurvePath,
                ..
            }
        ));
        assert_eq!(region_location(&outer, &[open], &point), Err(error.into()));
    }

    /// The strictly positive patch z = 1 + x² + y² has mixed control heights.
    /// Its plane section needs topology work even though the exact result is empty.
    #[test]
    fn profile_certificate_preserves_section_exhaustion() {
        let origin = Point3::new(0.into(), 0.into(), 0.into());
        let (u, v, d) = (Vector3::x(), Vector3::y(), Vector3::z());
        let base = Surface::plane(origin.clone(), u.clone(), v.clone()).unwrap();
        let axis = [(-1, 1), (0, -1), (1, 1)];
        let top = Surface::rational_bezier(
            axis.map(|(y, yy)| {
                axis.map(|(x, xx)| Point3::new(x.into(), y.into(), (1 + xx + yy).into()))
                    .to_vec()
            })
            .to_vec(),
            vec![vec![Real::one(); 3]; 3],
        )
        .unwrap();
        let profile = rectangle(0, 1, 0);
        let certify =
            || top_above_base_on_profile(&base, &top, (&origin, &u, &v, &d), &profile, &[]);
        let mut observed = None;
        let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
            .evaluate(|| observed = Some(certify()));
        assert_eq!(denied.result.unwrap_err().limit(), 0);
        assert!(
            matches!(
                observed,
                Some(Err(BuildError::Geometry(
                    GeometryError::PolynomialTopology(
                        hypersolve::bivariate_topology::BivariateTopologyError::BudgetExhausted
                    )
                )))
            ),
            "{observed:?}"
        );
        assert!(certify().unwrap());
    }

    /// The plane z = 0 cuts the tensor z = x - 1 along x = 1. Its height is
    /// strictly positive on the square [2, 3]² and strictly negative to the left of x = 1.
    #[test]
    fn one_section_outside_profile_allows_positive_height_only() {
        let origin = Point3::new(0.into(), 0.into(), 0.into());
        let (u, v, d) = (Vector3::x(), Vector3::y(), Vector3::z());
        let base = Surface::plane(origin.clone(), u.clone(), v.clone()).unwrap();
        let top = Surface::rational_bezier(
            [0, 4]
                .map(|y| {
                    [-2, 4]
                        .map(|x| Point3::new(x.into(), y.into(), (x - 1).into()))
                        .to_vec()
                })
                .to_vec(),
            vec![vec![Real::one(); 2]; 2],
        )
        .unwrap();
        assert!(matches!(
            base.intersect_surface(&top).unwrap(),
            SurfaceSurfaceIntersection::Curve(_)
        ));
        let certify = |left, right| {
            let profile = rectangle(left, right, 2);
            top_above_base_on_profile(&base, &top, (&origin, &u, &v, &d), &profile, &[]).unwrap()
        };
        // A section along x=1 meets just one unit of the profile's
        // left edge. The remaining section prevents a full boundary proof.
        let partial = rectangle(1, 3, 2);
        let partial_run =
            || top_above_base_on_profile(&base, &top, (&origin, &u, &v, &d), &partial, &[]);
        assert!(matches!(
            with_refused_reservation::<hypercurve::CurveParameterRange2, _>(0, partial_run),
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
        assert!(!partial_run().unwrap());
        let above = rectangle(2, 3, 2);
        let retry = || top_above_base_on_profile(&base, &top, (&origin, &u, &v, &d), &above, &[]);
        assert!(matches!(
            crate::reservation::with_refused_layout::<CurvePoint2, _>(Some(4), 0, retry),
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
        assert!(retry().unwrap());
        assert!(certify(2, 3));
        assert!(!certify(-1, 0));
        // A positive height at the centre cannot certify a profile crossed by the section.
        assert!(!certify(0, 4));
    }
}
