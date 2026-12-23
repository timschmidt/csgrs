//! Exact images of retained parameter-plane curves on rational tensor patches.
//!
//! A surface intersection generally creates a spatial curve outside every
//! fixed-degree rational family. When one operand is a positive-weight
//! rational Bézier tensor, the intersection is the image of a selected planar
//! branch in that tensor's own unit chart. This carrier keeps the original
//! tensor and the original Hypercurve source; it never fits or materializes
//! independent spatial coordinates.

use super::*;

/// Borrowed definition of a retained tensor-image curve.
///
/// The image is `S(x(t), y(t))`, where `S` is the tensor and
/// `t = source_offset + source_scale*s` for spatial parameter `s`.
#[derive(Clone, Copy, Debug)]
pub struct TensorCurveGeometry<'a> {
    /// Positive-weight rational Bézier tensor on the unit square.
    pub surface: &'a Surface,
    /// Original source curve in the tensor's UV chart.
    pub source: &'a Curve2,
    /// Nonzero scale from spatial to source parameters.
    pub source_scale: &'a Real,
    /// Offset from spatial to source parameters.
    pub source_offset: &'a Real,
}

/// Retained composition of a finite UV source with a rational Bézier tensor.
#[derive(Clone, Debug)]
pub(crate) struct TensorCurve3 {
    /// Bounded positive-weight patch that owns the UV chart.
    pub(crate) surface: Surface,
    /// Selected planar curve in that chart, including its directed trim.
    pub(crate) source: Curve2,
    /// Nonzero coefficient of the spatial parameter in the source chart.
    pub(crate) source_scale: Real,
    /// Source parameter at spatial parameter zero.
    pub(crate) source_offset: Real,
}

impl Curve3 {
    /// Lifts an exact UV curve through a positive-weight rational Bézier
    /// tensor without fitting or materializing it.
    ///
    /// The complete UV curve must lie in the closed unit square. An enclosing
    /// box suffices when it fits. Otherwise, exact tests of the selected
    /// image can prove containment or escape, or return a typed blocker.
    /// Represented endpoint intervals use the unit spatial chart. Selected
    /// intervals retain their source parameters up to traversal sign.
    /// The patch may be noninjective and the lifted curve may self-intersect.
    pub fn tensor_image(surface: Surface, source: Curve2) -> GeometryResult<Self> {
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
            Self::from_tensor_image(TensorCurve3 {
                surface,
                source,
                source_scale,
                source_offset,
            })
        })
    }

    /// Validate the chart, source endpoints and affine parameter map before storing the image.
    pub(crate) fn from_tensor_image(image: TensorCurve3) -> GeometryResult<Self> {
        crate::context::strict(|| {
            if !matches!(
                image.surface.data.geometry,
                SurfaceGeometry::RationalBezier(_)
            ) {
                return Err(GeometryError::UnsupportedImageSurface);
            }
            if decided_order(compare_reals(
                &image.source_scale,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
            {
                return Err(GeometryError::InvalidParameterDomain);
            }
            image.surface.validate_tensor_pcurve_domain(&image.source)?;
            let (start, end) = image.source.parameter_endpoints();
            image.source.point_at(start)?;
            image.source.point_at(end)?;
            let domain = image.spatial_domain()?;
            Ok(Self::from_parts(
                CurveGeometry3::TensorImage(Box::new(image)),
                domain,
            ))
        })
    }

    /// Borrows the retained tensor, UV source and parameter map.
    pub fn tensor_geometry(&self) -> Option<TensorCurveGeometry<'_>> {
        let CurveGeometry3::TensorImage(image) = &self.data.geometry else {
            return None;
        };
        Some(TensorCurveGeometry {
            surface: &image.surface,
            source: &image.source,
            source_scale: &image.source_scale,
            source_offset: &image.source_offset,
        })
    }
}

impl Curve3 {
    /// Returns a native query view of a tensor iso-line's complete image.
    /// Composes the source's axis-aligned similarity with its retained spatial
    /// chart, then restricts/reverses the native iso-curve over that image.
    /// The returned curve uses its native parameter domain; its parameter is
    /// not asserted equal to this curve's spatial parameter. `None` when the
    /// selected chart does not supply this proof.
    pub(crate) fn tensor_image_as_iso_curve(&self) -> GeometryResult<Option<Curve3>> {
        let CurveGeometry3::TensorImage(image) = &self.data.geometry else {
            return Ok(None);
        };
        let order =
            |a: &Real, b: &Real| decided_order(compare_reals(a, b, crate::STRICT_PREDICATES));
        let original = image
            .source
            .source_restriction()
            .map_or(&image.source, |(original, _, _)| original);
        // The recognizer supplies the varying tensor coordinate's affine
        // law in the original polynomial branch parameter.
        let Some(chart) = super::plane_tensor::iso_line_with_range(
            original,
            original.polynomial_branch().is_none(),
        )?
        else {
            return Ok(None);
        };
        let iso = image.surface.iso_curve(chart.axis, &chart.constant)?;
        // Compose both exact chart laws before selecting the native interval.
        let Some((start, end)) = self.domain().try_real_endpoints() else {
            return Ok(None);
        };
        let first = &chart.offset + &chart.scale * image.parameter(start);
        let last = &chart.offset + &chart.scale * image.parameter(end);
        if order(start, &Real::zero())? == Ordering::Equal
            && order(end, &Real::one())? == Ordering::Equal
            && order(&first, &Real::zero())? == Ordering::Equal
            && order(&last, &Real::one())? == Ordering::Equal
        {
            return Ok(Some(iso));
        }
        Ok(match order(&first, &last)? {
            Ordering::Less => Some(iso.subcurve(&first, &last)?),
            Ordering::Greater => Some(iso.subcurve(&last, &first)?.reversed()?),
            Ordering::Equal => None,
        })
    }
}

impl TensorCurve3 {
    /// Apply the retained affine map to a represented spatial parameter.
    pub(super) fn parameter(&self, s: &Real) -> Real {
        &self.source_offset + &self.source_scale * s
    }

    /// Invert the nonzero affine source map on the exact UV domain, preserving
    /// selected endpoints and ordering the spatial limits increasingly.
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

    /// Evaluate represented UV coordinates or certify scalar candidates for a
    /// selected polynomial point, then evaluate the patch in its native chart.
    pub(super) fn point_at(&self, s: &Real) -> GeometryResult<Point3> {
        let uv = match represented_curve_point(&self.source, &self.parameter(s)) {
            Ok(uv) => uv,
            Err(GeometryError::UnsupportedPcurveContour) => self
                .certified_source_uv(&self.parameter(s))?
                .ok_or(GeometryError::UnsupportedPcurveContour)?,
            Err(error) => return Err(error),
        };
        self.surface
            .evaluate_real(&Point2::new(uv.x().clone(), uv.y().clone()))
    }

    /// An exact scalar UV point for a selected source point, when one
    /// coordinate has a scalar view (or is proved equal to a patch-boundary
    /// value 0 or 1, or to an exact root candidate of the projection-event
    /// resultant) and the other is a root of the source's
    /// defining polynomial at that value. The bounded factor search proposes
    /// rational values and supported linear through quartic radical roots. Each candidate is
    /// accepted only after an exact comparison with the selected coordinate;
    /// other coordinates return `None` and stay unmaterialized.
    /// Invalid inputs and exhausted work or candidate storage propagate.
    fn certified_source_uv(&self, t: &Real) -> GeometryResult<Option<CurvePoint2>> {
        self.certified_scalar_uv(&self.source.point_at(&t.clone().into())?)
    }

    /// Scalar evaluation at a possibly selected spatial parameter: the joint
    /// point when its UV preimage is certified scalar, as for
    /// [`Self::certified_source_uv`].
    pub(super) fn certified_point(&self, s: &Parameter) -> GeometryResult<Point3> {
        if let Some(value) = s.try_real() {
            return self.point_at(value);
        }
        let mapped = s.affine_image(&self.source_scale, &self.source_offset)?;
        let selected = self.source.point_at(&mapped.curve_parameter())?;
        let uv = self
            .certified_scalar_uv(&selected)?
            .ok_or(GeometryError::UnrepresentableParameter)?;
        self.surface
            .evaluate_real(&Point2::new(uv.x().clone(), uv.y().clone()))
    }

    /// Use the unmapped polynomial support to certify a scalar view of a selected
    /// UV point. A mapped branch or another source family declines this proof.
    fn certified_scalar_uv(
        &self,
        selected: &hypercurve::CurvePoint2,
    ) -> GeometryResult<Option<CurvePoint2>> {
        let source = self
            .source
            .source_restriction()
            .map_or(&self.source, |(original, _, _)| original);
        let Some(branch) = source.polynomial_branch() else {
            return Ok(None);
        };
        if branch.image_transform().is_some() || !branch.rational_maps().is_empty() {
            return Ok(None);
        }
        certified_scalar_point(selected, branch.topology().geometric_equation())
    }
}

impl TensorCurve3 {
    /// Joint evaluation at a possibly selected spatial parameter. The UV point
    /// keeps its selected source; the tensor retains its joint rational image.
    pub(super) fn geometric_point_at(&self, s: &Parameter) -> GeometryResult<GeometricPoint3> {
        let mapped = s.affine_image(&self.source_scale, &self.source_offset)?;
        if let Some(value) = mapped.try_real() {
            match represented_curve_point(&self.source, value) {
                Ok(uv) => {
                    return self
                        .surface
                        .evaluate_real(&Point2::new(uv.x().clone(), uv.y().clone()))
                        .map(GeometricPoint3::from_coordinates);
                }
                Err(GeometryError::UnsupportedPcurveContour) => {}
                Err(error) => return Err(error),
            }
        }
        let uv = self.source.point_at(&mapped.curve_parameter())?;
        self.surface.point_at(&uv)
    }

    /// First derivatives where the UV point and source tangent are
    /// represented; higher orders and selected fields remain typed blockers.
    pub(super) fn derivative_at(
        &self,
        s: &Parameter,
        order: usize,
    ) -> GeometryResult<GeometricVector3> {
        if order != 1 {
            return Err(GeometryError::UnsupportedSelectedEvaluation);
        }
        let mapped = s.affine_image(&self.source_scale, &self.source_offset)?;
        let value = mapped
            .try_real()
            .ok_or(GeometryError::UnsupportedSelectedEvaluation)?;
        let uv = represented_curve_point(&self.source, value)?;
        let tangent = self.source.derivatives_at(&mapped.curve_parameter(), 1)?;
        let (du, dv) = tangent[0]
            .represented_coordinates()
            .ok_or(GeometryError::UnsupportedSelectedEvaluation)?;
        let partials = self.surface.partials_at(&uv.into())?;
        let (Some(su), Some(sv)) = (partials.u.try_coordinates(), partials.v.try_coordinates())
        else {
            return Err(GeometryError::UnsupportedSelectedEvaluation);
        };
        Ok(GeometricVector3::from_coordinates(
            (su.clone() * du + sv.clone() * dv) * &self.source_scale,
        ))
    }

    /// The tensor control hull encloses the complete image.
    pub(super) fn bounds(&self) -> GeometryResult<Aabb> {
        match self.surface.bounds()? {
            SurfaceBounds::Bounded(bounds) => Ok(*bounds),
            SurfaceBounds::Unbounded => unreachable!("rational tensors are bounded"),
        }
    }

    /// Retain the corresponding source subrange and rebase the spatial trim
    /// to the unit interval. The signed scale preserves the chosen traversal.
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
        Curve3::from_tensor_image(Self {
            source: self.source.restrict_source(range)?,
            source_scale: source_end - &source_start,
            source_offset: source_start,
            ..self.clone()
        })
    }

    /// Restrict the UV source to the mapped spatial interval while retaining
    /// the original spatial chart, including non-scalar endpoints.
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

    /// Positive-weight tensor control points are affine-equivariant, so the
    /// transformed tensor has the same UV chart and the source is unchanged.
    pub(super) fn transformed(&self, transform: &Matrix4) -> GeometryResult<Curve3> {
        let SurfaceGeometry::RationalBezier(surface) = &self.surface.data.geometry else {
            unreachable!("tensor images retain rational Bézier tensors");
        };
        let controls = surface
            .control_points
            .iter()
            .map(|row| {
                row.iter()
                    .map(|point| transform_point(transform, point))
                    .collect::<GeometryResult<Vec<_>>>()
            })
            .collect::<GeometryResult<Vec<_>>>()?;
        Curve3::from_tensor_image(Self {
            surface: Surface::rational_bezier(controls, surface.weights.clone())?,
            ..self.clone()
        })
    }

    /// Compare source parameterizations independently of their retained intervals.
    /// Recognizes a proved unit-U chart reflection and the source's own
    /// reversal map. Callers comparing trimmed curves must also check the domains.
    pub(crate) fn parameterization_equals(&self, other: &Self) -> GeometryResult<bool> {
        let equal = |a: &Real, b: &Real| -> GeometryResult<bool> {
            Ok(decided_order(compare_reals(a, b, crate::STRICT_PREDICATES))? == Ordering::Equal)
        };
        if !equal(&self.source_scale, &other.source_scale)?
            || !equal(&self.source_offset, &other.source_offset)?
        {
            let (scale, offset) = other.source.reversal_parameter_affine_map()?;
            let source_scale = &scale * &other.source_scale;
            let source_offset = scale * &other.source_offset + offset;
            return if equal(&self.source_scale, &source_scale)?
                && equal(&self.source_offset, &source_offset)?
            {
                self.parameterization_equals(&Self {
                    source: other.source.reversed()?,
                    source_scale,
                    source_offset,
                    surface: other.surface.clone(),
                })
            } else {
                Ok(false)
            };
        }
        let a = self
            .source
            .source_restriction()
            .map_or(&self.source, |(source, _, _)| source);
        let b = other
            .source
            .source_restriction()
            .map_or(&other.source, |(source, _, _)| source);
        let same = |a: &Curve2, b: &Curve2| {
            a == b
                || matches!((a.polynomial_branch(),b.polynomial_branch()),
                (Some(a),Some(b)) if a.has_same_parameterization(b))
        };
        if self.surface.has_same_tensor_definition(&other.surface)? && same(a, b) {
            return Ok(true);
        }
        if !self
            .surface
            .tensor_definition_matches(&other.surface, true)?
        {
            return Ok(false);
        }
        // B_i^n(1-u)=B_(n-i)^n(u). Reversing every tensor control/weight
        // row is the exact chart law S_other(u,v)=S_self(1-u,v).
        let reflection = hypercurve::Similarity2::try_from_real_affine(
            -Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::one(),
            Real::zero(),
        )?;
        let aligned = b.transform_similarity(&reflection)?;
        Ok(same(a, &aligned))
    }
}

impl Surface {
    /// Recognize shared surface storage or equal rational Bézier control nets
    /// with the same weights and chart.
    pub(crate) fn has_same_tensor_definition(&self, other: &Self) -> GeometryResult<bool> {
        if Arc::ptr_eq(&self.data, &other.data) {
            return Ok(true);
        }
        self.tensor_definition_matches(other, false)
    }

    /// Compare both rational tensor control nets and their weights in strict
    /// order. Reflection pairs opposite columns in each row.
    fn tensor_definition_matches(&self, other: &Self, reflect_u: bool) -> GeometryResult<bool> {
        let (SurfaceGeometry::RationalBezier(a), SurfaceGeometry::RationalBezier(b)) =
            (&self.data.geometry, &other.data.geometry)
        else {
            return Ok(false);
        };
        if a.control_points.len() != b.control_points.len()
            || a.control_points[0].len() != b.control_points[0].len()
        {
            return Ok(false);
        }
        let equal = |x: &Real, y: &Real| -> GeometryResult<bool> {
            Ok(decided_order(compare_reals(x, y, crate::STRICT_PREDICATES))? == Ordering::Equal)
        };
        for (row_a, row_b) in a.control_points.iter().zip(&b.control_points) {
            for (i, p) in row_a.iter().enumerate() {
                let q = &row_b[if reflect_u { row_b.len() - 1 - i } else { i }];
                if !equal(&p.x, &q.x)? || !equal(&p.y, &q.y)? || !equal(&p.z, &q.z)? {
                    return Ok(false);
                }
            }
        }
        for (row_a, row_b) in a.weights.iter().zip(&b.weights) {
            for (i, p) in row_a.iter().enumerate() {
                let q = &row_b[if reflect_u { row_b.len() - 1 - i } else { i }];
                if !equal(p, q)? {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }
}

impl TensorCurve3 {
    /// Deterministic order of two definitions: tensor controls, weights and
    /// parameter map, then source identity. Distinct sources with equal
    /// tensors and maps have no admitted canonical order.
    pub(crate) fn canonical_order(&self, other: &Self) -> GeometryResult<Ordering> {
        let (SurfaceGeometry::RationalBezier(a), SurfaceGeometry::RationalBezier(b)) =
            (&self.surface.data.geometry, &other.surface.data.geometry)
        else {
            unreachable!("tensor images retain rational Bézier tensors");
        };
        let order =
            |x: &Real, y: &Real| decided_order(compare_reals(x, y, crate::STRICT_PREDICATES));
        let shape = (a.control_points.len(), a.control_points[0].len())
            .cmp(&(b.control_points.len(), b.control_points[0].len()));
        if shape != Ordering::Equal {
            return Ok(shape);
        }
        for (row_a, row_b) in a.control_points.iter().zip(&b.control_points) {
            for (p, q) in row_a.iter().zip(row_b) {
                for (x, y) in [(&p.x, &q.x), (&p.y, &q.y), (&p.z, &q.z)] {
                    let value = order(x, y)?;
                    if value != Ordering::Equal {
                        return Ok(value);
                    }
                }
            }
        }
        for (row_a, row_b) in a.weights.iter().zip(&b.weights) {
            for (x, y) in row_a.iter().zip(row_b) {
                let value = order(x, y)?;
                if value != Ordering::Equal {
                    return Ok(value);
                }
            }
        }
        for (x, y) in [
            (&self.source_scale, &other.source_scale),
            (&self.source_offset, &other.source_offset),
        ] {
            let value = order(x, y)?;
            if value != Ordering::Equal {
                return Ok(value);
            }
        }
        if self.source == other.source {
            Ok(Ordering::Equal)
        } else {
            Err(GeometryError::UnsupportedIntersection)
        }
    }

    /// Translates the tensor's control points; the UV chart is unchanged.
    pub(crate) fn translated(&self, offset: &Vector3) -> GeometryResult<Curve3> {
        self.transformed(&Matrix4::affine_translation(offset.0.clone()))
    }
}

impl TensorCurve3 {
    /// Exact parameter location of a represented point on the tensor image.
    ///
    /// The coordinate pullbacks `g_k = X_k - p_k W` vanish together exactly at
    /// the point's UV preimages. The source is intersected with the complete
    /// zero set of one pullback (Hypercurve native branch intersection), and
    /// a contact is kept only where the other two pullbacks vanish too, by
    /// exact rational forms at its selected UV point. A pullback containing
    /// the source, or with coefficients the topology cannot decompose (a
    /// radical coordinate value), is replaced by another coordinate.
    pub(super) fn parameters_of(&self, point: &Point3) -> GeometryResult<CurveParameterLocation> {
        use hypersolve::BivariatePolynomial;
        use hypersolve::bivariate_arithmetic::{bivariate_scale, bivariate_subtract};
        let SurfaceGeometry::RationalBezier(patch) = &self.surface.data.geometry else {
            unreachable!("tensor images retain rational Bézier tensors");
        };
        let [x, y, z, weight] = surface_point::tensor_coefficients(patch.homogeneous_controls()?);
        let pullbacks =
            [(&x, &point.x), (&y, &point.y), (&z, &point.z)].map(|(coordinate, value)| {
                bivariate_subtract(coordinate, &bivariate_scale(weight.clone(), value))
            });
        let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
        let vanishes = |uv: &hypercurve::CurvePoint2, polynomial: &BivariatePolynomial| {
            Ok::<bool, GeometryError>(
                uv.rational_form(polynomial.clone(), one.clone())?
                    .compare_to_real(&Real::zero())?
                    == Ordering::Equal,
            )
        };
        let inverse = (Real::one() / &self.source_scale).map_err(GeometryError::Numeric)?;
        let offset = -&self.source_offset * &inverse;
        let spatial_domain = self.spatial_domain()?;
        'primary: for primary in 0..3 {
            let zeros = match super::implicit_tensor::unit_square_zeros(&pullbacks[primary]) {
                Ok(zeros) => zeros,
                // A zero pullback contains the whole patch, rather than being
                // an invalid inverse query. Radical coefficients can also need
                // another coordinate whose topology the owner can decompose.
                Err(GeometryError::PolynomialTopology(
                    hypersolve::bivariate_topology::BivariateTopologyError::UnsupportedCoefficient
                    | hypersolve::bivariate_topology::BivariateTopologyError::ZeroPolynomial,
                )) => continue 'primary,
                Err(error) => return Err(error),
            };
            let others = (0..3).filter(|k| *k != primary).collect::<Vec<_>>();
            let mut found: Vec<Parameter> = Vec::new();
            let mut push = |parameter: Parameter| -> GeometryResult<()> {
                if !spatial_domain.contains(&parameter)? {
                    return Ok(());
                }
                for existing in &found {
                    if existing.compare(&parameter)? == Ordering::Equal {
                        return Ok(());
                    }
                }
                found.push(parameter);
                Ok(())
            };
            for branch in &zeros.curves {
                let intersection = self.source.intersect_curve(branch)?;
                if !intersection.overlaps().is_empty()
                    || !intersection.parameter_components().is_empty()
                {
                    // The source lies along this pullback; use another one.
                    continue 'primary;
                }
                if let Some(blocker) = intersection.blockers().first() {
                    return Err(match blocker.kind() {
                        hypercurve::CurveIntersectionPairBlockerKind2::SharedComponent => {
                            continue 'primary;
                        }
                        hypercurve::CurveIntersectionPairBlockerKind2::Uncertain(reason) => {
                            GeometryError::PlanarClassificationUnresolved(*reason)
                        }
                        hypercurve::CurveIntersectionPairBlockerKind2::IncompleteReplay => {
                            GeometryError::UnsupportedParameterLocation
                        }
                    });
                }
                for contact in intersection.contacts() {
                    let uv = contact.point();
                    if vanishes(uv, &pullbacks[others[0]])? && vanishes(uv, &pullbacks[others[1]])?
                    {
                        push(
                            Parameter::from_curve(&contact.first().parameter()?)?
                                .affine_image(&inverse, &offset)?,
                        )?;
                    }
                }
            }
            for isolated in &zeros.points {
                if vanishes(isolated, &pullbacks[others[0]])?
                    && vanishes(isolated, &pullbacks[others[1]])?
                {
                    match self.source.point_locations(isolated)? {
                        hypercurve::CurvePointLocations2::Components(_) => {
                            return Err(GeometryError::UnsupportedParameterLocation);
                        }
                        hypercurve::CurvePointLocations2::EntireCurve => {
                            return Ok(CurveParameterLocation::EntireDomain);
                        }
                        hypercurve::CurvePointLocations2::Locations(locations) => {
                            for location in locations {
                                push(
                                    Parameter::from_curve(&location.parameter()?)?
                                        .affine_image(&inverse, &offset)?,
                                )?;
                            }
                        }
                    }
                }
            }
            // Order by spatial parameter.
            for index in 1..found.len() {
                let mut position = index;
                while position > 0
                    && found[position - 1].compare(&found[position])? == Ordering::Greater
                {
                    found.swap(position - 1, position);
                    position -= 1;
                }
            }
            return Ok(if found.is_empty() {
                CurveParameterLocation::None
            } else {
                CurveParameterLocation::Parameters(found)
            });
        }
        Err(GeometryError::UnsupportedParameterLocation)
    }
}

#[cfg(test)]
/// Native iso-curve extraction from ordinary and similarity-mapped tensor charts.
mod iso_chart_tests {
    use super::*;
    use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};

    /// Exact ratio for the nonunit chart and control coordinates in the iso fixtures.
    fn q(n: i32, d: i32) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }

    /// Build the patch (u,v,u²+2v) and the polynomial graph v=1/2 on its unit chart.
    fn fixture() -> (Surface, Curve2) {
        // S(u,v)=(u,v,u²+2v), in its exact Bernstein basis.
        let surface = Surface::rational_bezier(
            vec![
                vec![
                    Point3::origin(),
                    Point3::new(q(1, 2), 0.into(), 0.into()),
                    Point3::new(1.into(), 0.into(), 1.into()),
                ],
                vec![
                    Point3::new(0.into(), 1.into(), 2.into()),
                    Point3::new(q(1, 2), 1.into(), 2.into()),
                    Point3::new(1.into(), 1.into(), 3.into()),
                ],
            ],
            vec![vec![Real::one(); 3]; 2],
        )
        .unwrap();
        let topology = decompose_bivariate_curve(
            &hypersolve::BivariatePolynomial::new(vec![vec![(-1).into(), 2.into()]]),
            &BivariateCurveDomain {
                first: [0.into(), 1.into()],
                second: [0.into(), 1.into()],
            },
            Default::default(),
        )
        .unwrap();
        let set =
            hypercurve::PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
        assert_eq!(set.curves().len(), 1);
        (surface, set.curves()[0].clone())
    }

    /// Check every rational Bézier control and its unit weight against the analytic iso curve.
    fn assert_controls(curve: &Curve3, expected: Vec<Point3>) {
        let Curve3ExactData::RationalBezier {
            control_points,
            weights,
        } = curve.exact_data()
        else {
            panic!("native tensor iso view must retain its rational family");
        };
        assert_eq!(control_points, expected);
        assert!(weights.iter().all(|w| w == &Real::one()));
    }

    #[test]
    /// Check world controls after chart exchange, signed scaling, reversal and a further trim.
    fn swapped_scaled_iso_charts_preserve_exact_world_coefficients_and_traversal() {
        let (surface, source) = fixture();
        for (scale, offset, first, last) in [
            (Real::one(), Real::zero(), Real::zero(), Real::one()),
            (q(1, 2), q(1, 4), q(1, 4), q(3, 4)),
            (q(-1, 2), q(3, 4), q(3, 4), q(1, 4)),
        ] {
            // (u,v)=(scale/2+offset, scale*t+offset).
            let map = hypercurve::Similarity2::try_from_real_affine(
                0.into(),
                scale.clone(),
                scale.clone(),
                0.into(),
                offset.clone(),
                offset.clone(),
            )
            .unwrap();
            let retained =
                Curve3::tensor_image(surface.clone(), source.transform_similarity(&map).unwrap())
                    .unwrap();
            let native = retained.tensor_image_as_iso_curve().unwrap().unwrap();
            let u = &scale * q(1, 2) + &offset;
            let expected =
                |v: &Real| Point3::new(u.clone(), v.clone(), &u * &u + Real::from(2) * v);
            assert_controls(&native, vec![expected(&first), expected(&last)]);
            let reversed = retained
                .reversed()
                .unwrap()
                .tensor_image_as_iso_curve()
                .unwrap()
                .unwrap();
            assert_controls(&reversed, vec![expected(&last), expected(&first)]);
            // Consume the native result in a further exact restriction.
            let trimmed = native.subcurve(&q(1, 4), &q(3, 4)).unwrap();
            assert_controls(
                &trimmed,
                vec![
                    expected(&(&first + (&last - &first) * q(1, 4))),
                    expected(&(&first + (&last - &first) * q(3, 4))),
                ],
            );
        }
    }

    #[test]
    /// Recover the ordinary fixed-v quadratic and decline a rotated non-iso source.
    fn ordinary_iso_coefficients_and_non_axis_aligned_refusal_remain_distinct() {
        let (surface, source) = fixture();
        let retained = Curve3::tensor_image(surface.clone(), source.clone()).unwrap();
        assert_controls(
            &retained.tensor_image_as_iso_curve().unwrap().unwrap(),
            vec![
                Point3::new(0.into(), q(1, 2), 1.into()),
                Point3::new(q(1, 2), q(1, 2), 1.into()),
                Point3::new(1.into(), q(1, 2), 2.into()),
            ],
        );
        // Rotated/scaled source lies inside the unit square but is no iso-line.
        let map = hypercurve::Similarity2::try_from_real_affine(
            q(1, 4),
            q(-1, 4),
            q(1, 4),
            q(1, 4),
            q(1, 2),
            q(1, 4),
        )
        .unwrap();
        let retained =
            Curve3::tensor_image(surface, source.transform_similarity(&map).unwrap()).unwrap();
        assert!(retained.tensor_image_as_iso_curve().unwrap().is_none());
    }
}
