//! Exact affine lifts of retained planar curves, without replacing their source.

use super::*;

/// Borrowed definition of a planar spatial curve in its retained finite chart.
///
/// The image is `origin + u*x(t) + v*y(t)`, where
/// `t = source_offset + source_scale*s`. The source keeps its
/// procedural and selected-parameter evidence. The frame need not be orthogonal
/// or uniformly scaled. This is a definition, not a topology certificate.
#[derive(Clone, Copy, Debug)]
pub struct PlanarCurveGeometry<'a> {
    /// Original planar source.
    pub source: &'a Curve2,
    /// Origin of the injective affine plane frame.
    pub origin: &'a Point3,
    /// Image of the source x direction.
    pub u: &'a Vector3,
    /// Image of the source y direction.
    pub v: &'a Vector3,
    /// Nonzero scale from spatial to source parameters.
    pub source_scale: &'a Real,
    /// Offset from spatial to source parameters.
    pub source_offset: &'a Real,
}

/// Owned planar source, injective spatial frame and affine source-parameter chart.
#[derive(Clone, Debug)]
pub(crate) struct PlanarCurve3 {
    /// Original planar curve or its retained restriction.
    pub(crate) source: Curve2,
    /// Spatial image of the planar origin.
    pub(crate) origin: Point3,
    /// Spatial image of one unit of the planar x direction.
    pub(crate) u: Vector3,
    /// Spatial image of one unit of the planar y direction.
    pub(crate) v: Vector3,
    /// Nonzero slope from spatial parameter to planar source parameter.
    pub(crate) source_scale: Real,
    /// Planar source parameter at spatial parameter zero.
    pub(crate) source_offset: Real,
}

/// Materialize only an authored scalar query through its owning evaluator.
/// A lazy point view is not itself a claim that the coordinates are unavailable.
pub(crate) fn represented_curve_point(curve: &Curve2, t: &Real) -> GeometryResult<CurvePoint2> {
    let point = curve.point_at(&t.clone().into())?;
    if let Some(point) = point.coordinates() {
        return Ok(point.clone());
    }
    if let Some(view) = curve.analytic_parallel() {
        return Ok(view.parallel().point_at(t)?);
    }
    Err(GeometryError::UnsupportedPcurveContour)
}

impl Curve3 {
    /// Restricts a planar or tensor image in its existing parameter chart.
    /// Selected endpoints remain selected. An affine image delegates to its source.
    /// Other families return [`GeometryError::UnsupportedSelectedEvaluation`].
    /// Use [`Self::subcurve`] for represented trims on those native families.
    pub fn restrict_source(&self, range: ParameterRange) -> GeometryResult<Self> {
        crate::context::strict(|| {
            if !self.domain().contains(range.start())? || !self.domain().contains(range.end())? {
                return Err(GeometryError::ParameterOutsideDomain);
            }
            self.restrict_in_domain(range)
        })
    }

    /// Keep the current parameter chart after the caller has proved the
    /// range is contained in this curve. A split proves both halves at once.
    pub(super) fn restrict_in_domain(&self, range: ParameterRange) -> GeometryResult<Self> {
        let curve = match &self.data.geometry {
            CurveGeometry3::PlanarImage(image) => {
                Self::from_planar_image(image.restricted_to(&range)?)?
            }
            CurveGeometry3::TensorImage(image) => {
                Self::from_tensor_image(image.restricted_to(&range)?)?
            }
            CurveGeometry3::AffineImage(image) => Self::affine_image(
                image.source.restrict_source(range)?,
                image.transform.clone(),
            )?,
            _ => return Err(GeometryError::UnsupportedSelectedEvaluation),
        };
        Ok(curve.retaining_parameterization_of(self))
    }

    /// Lifts an exact planar source through an injective affine plane frame.
    ///
    /// Represented endpoint intervals use the unit chart. Selected intervals
    /// retain the source chart, negated when traversal is reversed. No selected
    /// endpoint is divided or materialized. Native evaluation, inverse queries and source authority are
    /// reused without fitting. This does not certify simplicity or a solid.
    pub fn planar_image(
        source: Curve2,
        origin: Point3,
        u: Vector3,
        v: Vector3,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let (start, end) = source.parameter_endpoints();
            let (source_scale, source_offset) =
                if let (Some(start), Some(end)) = (start.scalar(), end.scalar()) {
                    (end - start, start.clone())
                } else {
                    (
                        if start.compare(end)? == Ordering::Less {
                            Real::one()
                        } else {
                            -Real::one()
                        },
                        Real::zero(),
                    )
                };
            Self::from_planar_image(PlanarCurve3 {
                source,
                origin,
                u,
                v,
                source_scale,
                source_offset,
            })
        })
    }

    /// Validate the plane basis, chart slope and both source endpoints before installing the spatial domain.
    pub(crate) fn from_planar_image(image: PlanarCurve3) -> GeometryResult<Self> {
        crate::context::strict(|| {
            require_positive(
                &image.u.cross(&image.v).norm_squared(),
                GeometryError::DegeneratePlaneBasis,
            )?;
            if decided_order(compare_reals(
                &image.source_scale,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
            {
                return Err(GeometryError::InvalidParameterDomain);
            }
            // Membership and source validity are owned by the original curve.
            let (start, end) = image.source.parameter_endpoints();
            image.source.point_at(start)?;
            image.source.point_at(end)?;
            let domain = image.spatial_domain()?;
            Ok(Self::from_parts(
                CurveGeometry3::PlanarImage(Box::new(image)),
                domain,
            ))
        })
    }

    /// Borrows the complete retained planar source, frame and parameter map.
    pub fn planar_geometry(&self) -> Option<PlanarCurveGeometry<'_>> {
        let CurveGeometry3::PlanarImage(image) = &self.data.geometry else {
            return None;
        };
        Some(PlanarCurveGeometry {
            source: &image.source,
            origin: &image.origin,
            u: &image.u,
            v: &image.v,
            source_scale: &image.source_scale,
            source_offset: &image.source_offset,
        })
    }
}

impl PlanarCurve3 {
    /// Sufficient whole-image identity in the same spatial chart.
    /// It compares definitions after an exactly proved change of plane frame;
    /// no endpoint or sample agreement is used as a complete curve proof.
    pub(crate) fn parameterization_equals(&self, other: &Self) -> GeometryResult<bool> {
        let equal = |a: &Real, b: &Real| -> GeometryResult<bool> {
            Ok(decided_order(compare_reals(a, b, crate::STRICT_PREDICATES))? == Ordering::Equal)
        };
        // A native line has an affine world image even when the two plane
        // frames intersect rather than coincide. Compare its complete
        // coefficient law, not samples or values outside an active trim.
        let affine_line = |image: &Self| {
            let source = image
                .source
                .source_restriction()
                .map_or(&image.source, |(source, _, _)| source);
            let Some(CurveGeometry2::Line(line)) = source.geometry() else {
                return None;
            };
            let (dx, dy) = line.delta();
            let direction = image.u.clone() * dx + image.v.clone() * dy;
            Some((
                image.origin.clone()
                    + image.u.clone() * line.start().x()
                    + image.v.clone() * line.start().y()
                    + direction.clone() * &image.source_offset,
                direction * &image.source_scale,
            ))
        };
        if let (Some((first_origin, first_direction)), Some((second_origin, second_direction))) =
            (affine_line(self), affine_line(other))
        {
            for (a, b) in [
                &first_origin.x,
                &first_origin.y,
                &first_origin.z,
                &first_direction[0],
                &first_direction[1],
                &first_direction[2],
            ]
            .into_iter()
            .zip([
                &second_origin.x,
                &second_origin.y,
                &second_origin.z,
                &second_direction[0],
                &second_direction[1],
                &second_direction[2],
            ]) {
                if !equal(a, b)? {
                    return Ok(false);
                }
            }
            return Ok(true);
        }
        if !equal(&self.source_scale, &other.source_scale)?
            || !equal(&self.source_offset, &other.source_offset)?
        {
            // A point-ordered chord reverses its order chart as well as its
            // traversal. Transport the proved reversal map before comparing
            // whole source definitions; matching endpoints is insufficient.
            let (scale, offset) = other.source.reversal_parameter_affine_map()?;
            let source_scale = &scale * &other.source_scale;
            let source_offset = scale * &other.source_offset + offset;
            if equal(&self.source_scale, &source_scale)?
                && equal(&self.source_offset, &source_offset)?
            {
                return self.parameterization_equals(&Self {
                    source: other.source.reversed()?,
                    source_scale,
                    source_offset,
                    origin: other.origin.clone(),
                    u: other.u.clone(),
                    v: other.v.clone(),
                });
            }
            return Ok(false);
        }
        let definitions_equal = |a: &Curve2, b: &Curve2| -> GeometryResult<bool> {
            // Source restrictions and their traversal retain the authored
            // parameter chart. The caller checks the requested domain and
            // endpoint map; complete carrier equality is independent of a
            // restriction's traversal flag and selected interval.
            let a = a.source_restriction().map_or(a, |(source, _, _)| source);
            let b = b.source_restriction().map_or(b, |(source, _, _)| source);
            Ok(a == b
                || a.has_same_point_ordered_line_support_chart(b)?
                || same_polynomial_chart(a, b)?
                || matches!((a.analytic_parallel(), b.analytic_parallel()),
                (Some(a), Some(b)) if a.parallel() == b.parallel()))
        };
        let mut frame_equal = true;
        for (a, b) in [
            &self.origin.x,
            &self.origin.y,
            &self.origin.z,
            &self.u[0],
            &self.u[1],
            &self.u[2],
            &self.v[0],
            &self.v[1],
            &self.v[2],
        ]
        .into_iter()
        .zip([
            &other.origin.x,
            &other.origin.y,
            &other.origin.z,
            &other.u[0],
            &other.u[1],
            &other.u[2],
            &other.v[0],
            &other.v[1],
            &other.v[2],
        ]) {
            if !equal(a, b)? {
                frame_equal = false;
                break;
            }
        }
        if frame_equal {
            return definitions_equal(&self.source, &other.source);
        }
        let normal = self.u.cross(&self.v);
        for vector in [
            &other.origin - &self.origin,
            other.u.clone(),
            other.v.clone(),
        ] {
            if !equal(&normal.dot(&vector), &Real::zero())? {
                return Ok(false);
            }
        }
        let origin = project_point_to_plane_frame(&self.origin, &self.u, &self.v, &other.origin)?;
        let x = project_point_to_plane_frame(
            &self.origin,
            &self.u,
            &self.v,
            &(other.origin.clone() + &other.u),
        )?;
        let y = project_point_to_plane_frame(
            &self.origin,
            &self.u,
            &self.v,
            &(other.origin.clone() + &other.v),
        )?;
        let transform = hypercurve::Similarity2::try_from_real_affine(
            &x.x - &origin.x,
            &y.x - &origin.x,
            &x.y - &origin.y,
            &y.y - &origin.y,
            origin.x,
            origin.y,
        )?;
        let projected = other.source.transform_similarity(&transform)?;
        if other
            .source
            .parameter_domain()
            .start()
            .point_ordered_line_definition()
            .is_some()
            && (!other
                .source
                .has_same_point_ordered_line_support_chart(&projected)?
                || !other.source.start().coincides_with(&projected.start())?
                || !other.source.end().coincides_with(&projected.end())?)
        {
            // Equal world images do not identify point-order parameters in
            // different UV frames. Without explicit parameter transport, only
            // a pointwise-fixed line (proved by affine action on its two
            // distinct endpoints) can reuse the original geometric parameters.
            return Ok(false);
        }
        definitions_equal(&self.source, &projected)
    }

    /// Map a represented spatial parameter into the original source chart.
    pub(super) fn parameter(&self, s: &Real) -> Real {
        &self.source_offset + &self.source_scale * s
    }

    /// Invert the affine parameter map on both source bounds and return them in increasing spatial order.
    pub(super) fn spatial_domain(&self) -> GeometryResult<ParameterRange> {
        let inverse = (Real::one() / &self.source_scale).map_err(GeometryError::Numeric)?;
        let offset = -&self.source_offset * &inverse;
        let source = self.source.parameter_domain();
        let mut start = Parameter::from_curve(source.start())?.affine_image(&inverse, &offset)?;
        let mut end = Parameter::from_curve(source.end())?.affine_image(&inverse, &offset)?;
        if start.compare(&end)? == Ordering::Greater {
            std::mem::swap(&mut start, &mut end);
        }
        ParameterRange::new(start, end)
    }

    /// Embed planar coordinates in the retained affine frame.
    pub(super) fn lift(&self, point: &CurvePoint2) -> Point3 {
        self.origin.clone() + self.u.clone() * point.x() + self.v.clone() * point.y()
    }

    /// Map a scalar parameter to the source, require represented coordinates and lift them to space.
    pub(super) fn point_at(&self, s: &Real) -> GeometryResult<Point3> {
        Ok(self.lift(&represented_curve_point(&self.source, &self.parameter(s))?))
    }

    /// Scalar evaluation at a possibly selected spatial parameter. A selected
    /// point of a polynomial-branch source whose image is a certified
    /// similarity view is certified exactly against the branch's defining
    /// polynomial carried into the image chart, then lifted. Other selected
    /// points have no scalar view.
    pub(super) fn certified_point(&self, s: &Parameter) -> GeometryResult<Point3> {
        use hypersolve::BivariatePolynomial;
        use hypersolve::bivariate_arithmetic::{
            bivariate_add, bivariate_multiply, bivariate_scale,
        };
        if let Some(value) = s.try_real() {
            match self.point_at(value) {
                // A scalar parameter can still select a point without a
                // scalar view; certify it below.
                Err(GeometryError::UnsupportedPcurveContour) => {}
                other => return other,
            }
        }
        let mapped = s.affine_image(&self.source_scale, &self.source_offset)?;
        let selected = self.source.point_at(&mapped.curve_parameter())?;
        if let Some(coordinates) = selected.coordinates() {
            return Ok(self.lift(coordinates));
        }
        let original = self
            .source
            .source_restriction()
            .map_or(&self.source, |(original, _, _)| original);
        let Some(branch) = original.polynomial_branch() else {
            return Err(GeometryError::UnrepresentableParameter);
        };
        if let Some(image) = certified_branch_point(&selected, branch)? {
            return Ok(self.lift(&image));
        }
        // The composed-equation fallback is used only for similarity views.
        let Some([a, b, d, e, x, y]) = optional_chart(branch.certify_affine_view())? else {
            return Err(GeometryError::UnrepresentableParameter);
        };
        if optional_chart(branch.certify_similarity_view())?.is_none() {
            return Err(GeometryError::UnrepresentableParameter);
        };
        let defining = branch.topology().geometric_equation();
        // F(T^-1(X, Y)) for the exact affine view T, composed exactly.
        let equation = {
            // F(T^-1(X, Y)) with T(p) = M p + t, so T^-1(q) = M^-1 (q - t).
            let (a, b, d, e, x, y) = (&a, &b, &d, &e, &x, &y);
            let determinant = a * e - b * d;
            let inverse = |value: Real| (value / &determinant).map_err(GeometryError::Numeric);
            let p1 = inverse(e.clone())?;
            let q1 = inverse(-b.clone())?;
            let p2 = inverse(-d.clone())?;
            let q2 = inverse(a.clone())?;
            let r1 = -(&p1 * x + &q1 * y);
            let r2 = -(&p2 * x + &q2 * y);
            let first = BivariatePolynomial::new(vec![vec![r1, q1], vec![p1]]);
            let second = BivariatePolynomial::new(vec![vec![r2, q2], vec![p2]]);
            let powers = |base: &BivariatePolynomial, count: usize| {
                let mut powers = vec![BivariatePolynomial::new(vec![vec![Real::one()]])];
                for _ in 1..count {
                    let next = bivariate_multiply(powers.last().expect("nonempty"), base);
                    powers.push(next);
                }
                powers
            };
            let rows = defining.coefficients.len().max(1);
            let columns = defining
                .coefficients
                .iter()
                .map(Vec::len)
                .max()
                .unwrap_or(1)
                .max(1);
            let first_powers = powers(&first, rows);
            let second_powers = powers(&second, columns);
            let mut composed = BivariatePolynomial::new(Vec::new());
            for (i, row) in defining.coefficients.iter().enumerate() {
                for (j, coefficient) in row.iter().enumerate() {
                    composed = bivariate_add(
                        &composed,
                        &bivariate_scale(
                            bivariate_multiply(&first_powers[i], &second_powers[j]),
                            coefficient,
                        ),
                    );
                }
            }
            composed
        };
        let point = super::certified_scalar_point(&selected, &equation)?
            .ok_or(GeometryError::UnrepresentableParameter)?;
        Ok(self.lift(&point))
    }

    /// Lift the requested positive-order source derivative and multiply by the chart slope raised to that order.
    pub(super) fn derivative_at(
        &self,
        s: &Parameter,
        order: usize,
    ) -> GeometryResult<GeometricVector3> {
        let mapped = s.affine_image(&self.source_scale, &self.source_offset)?;
        let mut derivatives = self
            .source
            .derivatives_at(&mapped.curve_parameter(), order)?;
        let mut power = Real::one();
        for _ in 0..order {
            power *= &self.source_scale;
        }
        Ok(GeometricVector3::from_planar(
            derivatives.pop().expect("positive derivative order"),
            self.u.clone() * &power,
            self.v.clone() * power,
        ))
    }

    /// Preserve the owner's chart and return its exact map to the target
    /// spatial interval. A procedural planar image needs a certified similarity
    /// in parameter space; arbitrary affine source images remain unsupported.
    pub(crate) fn materialize_plane_projection(
        &self,
        origin: &Point3,
        u: &Vector3,
        v: &Vector3,
    ) -> GeometryResult<MaterializedSurfacePcurve> {
        let project = |point: &Point3| project_point_to_plane_frame(origin, u, v, point);
        let projected_origin = project(&self.origin)?;
        let x = project(&(self.origin.clone() + &self.u))?;
        let y = project(&(self.origin.clone() + &self.v))?;
        let transform = hypercurve::Similarity2::try_from_real_affine(
            &x.x - &projected_origin.x,
            &y.x - &projected_origin.x,
            &x.y - &projected_origin.y,
            &y.y - &projected_origin.y,
            projected_origin.x,
            projected_origin.y,
        )?;
        let curve = self.source.transform_similarity(&transform)?;
        let scale = (Real::one() / &self.source_scale).map_err(GeometryError::Numeric)?;
        let offset = -&self.source_offset * &scale;
        Ok(MaterializedSurfacePcurve {
            curve,
            correspondence: SurfacePcurveCorrespondence::Affine { scale, offset },
        })
    }

    /// Enclose the affine image of the four corners of the source bounding rectangle.
    pub(super) fn bounds(&self) -> GeometryResult<Aabb> {
        let bounds = self.source.bounds()?;
        exact_point_bounds(&[
            self.lift(&CurvePoint2::new(
                bounds.min_x().clone(),
                bounds.min_y().clone(),
            )),
            self.lift(&CurvePoint2::new(
                bounds.min_x().clone(),
                bounds.max_y().clone(),
            )),
            self.lift(&CurvePoint2::new(
                bounds.max_x().clone(),
                bounds.min_y().clone(),
            )),
            self.lift(&CurvePoint2::new(
                bounds.max_x().clone(),
                bounds.max_y().clone(),
            )),
        ])
    }

    /// Restrict at two represented spatial parameters, retaining the original source-to-world frame and chart.
    pub(super) fn restricted(&self, start: &Real, end: &Real) -> GeometryResult<Curve3> {
        let source_start = self.parameter(start);
        let source_end = self.parameter(end);
        let (lower, upper) = if decided_order(compare_reals(
            &source_start,
            &source_end,
            crate::STRICT_PREDICATES,
        ))? == Ordering::Less
        {
            (&source_start, &source_end)
        } else {
            (&source_end, &source_start)
        };
        let range =
            hypercurve::CurveParameterRange2::try_new(lower.clone().into(), upper.clone().into())?;
        Curve3::from_planar_image(Self {
            source: self.source.restrict_source(range)?,
            source_scale: source_end - &source_start,
            source_offset: source_start,
            ..self.clone()
        })
    }

    /// Transport selected or represented bounds into the source chart and retain the restricted source without rebasing.
    pub(super) fn restricted_to(&self, range: &ParameterRange) -> GeometryResult<Self> {
        let source_range = range.affine_image(&self.source_scale, &self.source_offset)?;
        let domain = self.source.parameter_domain();
        let source = if source_range
            .start()
            .curve_parameter()
            .compare(domain.start())?
            == Ordering::Equal
            && source_range.end().curve_parameter().compare(domain.end())? == Ordering::Equal
        {
            self.source.clone()
        } else {
            self.source
                .restrict_source(hypercurve::CurveParameterRange2::try_new(
                    source_range.start().curve_parameter(),
                    source_range.end().curve_parameter(),
                )?)?
        };
        Ok(Self {
            source,
            ..self.clone()
        })
    }

    /// Test membership in the supporting plane, project the point and transport the source preimages back into increasing spatial order. Continuous preimages retain their parameter sets.
    pub(super) fn parameters_of(
        &self,
        point: &GeometricPoint3,
    ) -> GeometryResult<CurveParameterLocation> {
        let normal = self.u.cross(&self.v);
        if point.compare_linear_form(&normal, &normal.dot(&Vector3::from(self.origin.clone())))?
            != Ordering::Equal
        {
            return Ok(CurveParameterLocation::None);
        }
        let uv = point.projected_to_plane_frame(&self.origin, &self.u, &self.v)?;
        let locations = self.source.point_locations(&uv)?;
        let locations = match locations {
            hypercurve::CurvePointLocations2::Components(components) => {
                let inverse = (Real::one() / &self.source_scale).map_err(GeometryError::Numeric)?;
                let offset = -&self.source_offset * &inverse;
                return parameter_components::spatial_components(
                    &components,
                    &inverse,
                    &offset,
                    &self.spatial_domain()?,
                );
            }
            hypercurve::CurvePointLocations2::EntireCurve => {
                return Ok(CurveParameterLocation::EntireDomain);
            }
            hypercurve::CurvePointLocations2::Locations(locations) => locations,
        };
        let inverse = (Real::one() / &self.source_scale).map_err(GeometryError::Numeric)?;
        let offset = -&self.source_offset * &inverse;
        let domain = self.spatial_domain()?;
        let mut result = Vec::with_capacity(locations.len());
        for location in locations {
            let parameter =
                Parameter::from_curve(&location.parameter()?)?.affine_image(&inverse, &offset)?;
            if domain.contains(&parameter)? {
                result.push(parameter);
            }
        }
        // A reversed chart reverses the source query's ordered roots.
        if decided_order(compare_reals(
            &inverse,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == Ordering::Less
        {
            result.reverse();
        }
        Ok(if result.is_empty() {
            CurveParameterLocation::None
        } else {
            CurveParameterLocation::Parameters(result)
        })
    }

    /// Transform the frame origin and directions, then validate that the transformed lift remains injective.
    pub(super) fn transformed(&self, transform: &Matrix4) -> GeometryResult<Curve3> {
        Curve3::from_planar_image(Self {
            origin: transform_point(transform, &self.origin)?,
            u: transform.transform_direction3(&self.u),
            v: transform.transform_direction3(&self.v),
            ..self.clone()
        })
    }
}

/// Follow retained rational maps and similarities back to the point
/// selected on the source branch. A point without an exportable
/// definition still permits a direct coordinate proof. Do not treat
/// a failed export as evidence that the source has been reached.
pub(super) fn branch_source_point(
    mut base: hypercurve::CurvePoint2,
) -> GeometryResult<hypercurve::CurvePoint2> {
    loop {
        let definition = base.definition();
        #[cfg(test)]
        let definition = crate::error::refusals::Query::BranchSource.inject(definition);
        match definition {
            Ok(
                hypercurve::CurvePointDefinition2::RationalImage { source, .. }
                | hypercurve::CurvePointDefinition2::Similarity { source, .. },
            ) => base = source,
            Ok(_) => return Ok(base),
            Err(hypercurve::ExactCurveError::Blocked(blocker))
                if blocker.reason() == hypercurve::UncertaintyReason::Unsupported =>
            {
                return Ok(base);
            }
            Err(error) => return Err(error.into()),
        }
    }
}

/// Test a shared parameterization after removing source restrictions.
/// The caller checks the requested range and traversal. A failed
/// polynomial proof allows another chart only if resources remain.
pub(super) fn same_polynomial_chart(a: &Curve2, b: &Curve2) -> GeometryResult<bool> {
    let (Some(a), Some(b)) = (a.polynomial_branch(), b.polynomial_branch()) else {
        return Ok(false);
    };
    Ok(optional_chart(a.certify_same_parameterization(b))?.is_some())
}

/// An unavailable chart permits another representation. Refused storage
/// or work must reach the spatial caller before a fallback is attempted.
pub(super) fn optional_chart<T>(
    result: hypercurve::Classification<T>,
) -> GeometryResult<Option<T>> {
    match result {
        hypercurve::Classification::Uncertain(reason) if !reason.is_resource_failure() => Ok(None),
        proof => super::resolve_planar_classification(proof).map(Some),
    }
}

/// Certifies a selected point of a mapped polynomial branch: the unmapped
/// source point is certified in the branch's own chart, where its selection
/// was made, carried exactly through the composed affine view or, for other
/// maps, through every retained rational map and the final similarity, and
/// accepted only when proved equal to the selected image. A mismatch
/// or inconclusive comparison declines the candidate. Preserve invalid
/// input and resource errors even on the second coordinate.
pub(crate) fn certified_branch_point(
    selected: &hypercurve::CurvePoint2,
    branch: &hypercurve::PolynomialCurveBranch2,
) -> GeometryResult<Option<CurvePoint2>> {
    let base = branch_source_point(selected.clone())?;
    let image = if let Some([a, b, d, e, x, y]) = optional_chart(branch.certify_affine_view())? {
        let Some(source_point) =
            super::certified_scalar_point(&base, branch.topology().geometric_equation())?
        else {
            return Ok(None);
        };
        let (px, py) = (source_point.x(), source_point.y());
        CurvePoint2::new(&a * px + &b * py + x, &d * px + &e * py + y)
    } else if branch.rational_maps().is_empty() {
        return Ok(None);
    } else {
        let Some(source_point) =
            super::certified_scalar_point(&base, branch.topology().geometric_equation())?
        else {
            return Ok(None);
        };
        let mut image = hypercurve::CurvePoint2::from(source_point);
        for map in branch.rational_maps() {
            image = image.rational_image(map)?;
        }
        let Some(point) = image.coordinates() else {
            return Ok(None);
        };
        let (px, py) = (point.x(), point.y());
        match branch.image_transform() {
            Some(transform) => {
                let (a, b, d, e, x, y) = transform.affine_components();
                CurvePoint2::new(a * px + b * py + x, d * px + e * py + y)
            }
            None => point.clone(),
        }
    };
    let candidate: hypercurve::CurvePoint2 = image.clone().into();
    for axis in [hypercurve::Axis2::X, hypercurve::Axis2::Y] {
        let comparison = selected.compare_coordinate(&candidate, axis);
        #[cfg(test)]
        let comparison = match axis {
            hypercurve::Axis2::X => crate::error::refusals::Query::BranchX,
            hypercurve::Axis2::Y => crate::error::refusals::Query::BranchY,
        }
        .inject(comparison);
        match comparison.map_err(GeometryError::from) {
            Ok(std::cmp::Ordering::Equal) => {}
            Ok(_) => return Ok(None),
            Err(error) if error.allows_alternative_proof() => return Ok(None),
            Err(error) => return Err(error),
        }
    }
    Ok(Some(image))
}

/// Unwrapping a branch or comparing its lifted coordinates can decline.
/// A denied operation cannot supply an absent scalar view.
#[cfg(test)]
#[test]
fn certified_branch_refusals() {
    use crate::error::refusals::{Query, check};
    let equation = hypersolve::BivariatePolynomial::new(vec![
        vec![0.into(), (-1).into()],
        vec![],
        vec![1.into()],
    ]);
    let zeros = super::implicit_tensor::unit_square_zeros(&equation).unwrap();
    let curve = &zeros.curves[0];
    let branch = curve.polynomial_branch().unwrap();
    let selected = curve.start();
    use hypercurve::UncertaintyReason::{BudgetExhausted, StorageUnavailable, Unsupported};
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    let decline = |reason| optional_chart::<()>(Classification::Uncertain(reason));
    assert_eq!(decline(Unsupported), Ok(None));
    assert_eq!(
        decline(StorageUnavailable),
        Err(GeometryError::PlanarClassificationUnresolved(
            StorageUnavailable
        ))
    );
    let graph = || super::tensor_graph::polynomial_graph_piece(curve);
    let circle = || super::tensor_graph::circular_arc_of(curve);
    let denied = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        for result in [
            graph().err(),
            circle().err(),
            same_polynomial_chart(curve, curve).err(),
            optional_chart(branch.certify_polynomial_identity(&equation)).err(),
        ] {
            assert_eq!(
                result,
                Some(GeometryError::PlanarClassificationUnresolved(
                    BudgetExhausted
                ))
            );
        }
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert!(same_polynomial_chart(curve, curve).unwrap());
    assert_eq!(
        optional_chart(branch.certify_polynomial_identity(&equation)),
        Ok(Some(()))
    );
    assert!(graph().unwrap().is_some());
    assert!(circle().unwrap().is_none());
    let recover = || certified_branch_point(&selected, branch);
    let point = recover().unwrap().unwrap();
    assert_eq!(point.y(), &(point.x() * point.x()));
    for query in [Query::BranchSource, Query::BranchX, Query::BranchY] {
        check(query, recover, |error| error);
        assert_eq!(recover(), Ok(Some(point.clone())));
    }
}
