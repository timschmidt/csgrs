//! Inverse queries on a tensor image. Represented coordinates admit
//! individual polynomial tests. Joint projections also cover retained
//! selections and positive-dimensional preimages.
use super::*;

/// A shared component can make this coordinate unsuitable for isolation.
/// A storage or work refusal anywhere in the report takes precedence, then
/// a proved undefined predicate. Otherwise preserve the first pair diagnosis.
/// A shared support by itself does not prove an undefined predicate.
fn try_next_coordinate<'a>(
    component: bool,
    mut blockers: impl Iterator<Item = &'a hypercurve::CurveIntersectionPairBlockerKind2>,
) -> GeometryResult<bool> {
    use hypercurve::CurveIntersectionPairBlockerKind2::*;
    let first = blockers.next();
    let mut boundary = false;
    for blocker in first.into_iter().chain(blockers) {
        if let Uncertain(reason) = blocker {
            if reason.is_resource_failure() {
                return Err(GeometryError::PlanarClassificationUnresolved(*reason));
            }
            boundary |= *reason == hypercurve::UncertaintyReason::Boundary;
        }
    }
    if boundary {
        return Err(GeometryError::PlanarClassificationUnresolved(
            hypercurve::UncertaintyReason::Boundary,
        ));
    }
    if component {
        return Ok(true);
    }
    match first {
        Some(SharedComponent) => Ok(true),
        Some(Uncertain(reason)) => Err(GeometryError::PlanarClassificationUnresolved(*reason)),
        Some(IncompleteReplay) => Err(GeometryError::UnsupportedParameterLocation),
        None => Ok(false),
    }
}

/// A shared span, positive-dimensional preimage or incomplete replay
/// cannot hide a failed decision about another pair in the same report.
#[test]
fn tensor_pullback_blocker_priority() {
    use hypercurve::{CurveIntersectionPairBlockerKind2::*, UncertaintyReason};
    assert_eq!(
        try_next_coordinate(false, [SharedComponent].iter()),
        Ok(true)
    );
    assert_eq!(try_next_coordinate(true, [].iter()), Ok(true));
    assert_eq!(try_next_coordinate(false, [].iter()), Ok(false));
    assert_eq!(
        try_next_coordinate(false, [IncompleteReplay].iter()),
        Err(GeometryError::UnsupportedParameterLocation)
    );
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::Boundary,
    ] {
        for component in [false, true] {
            for earlier in [
                SharedComponent,
                IncompleteReplay,
                Uncertain(UncertaintyReason::Predicate),
            ] {
                assert_eq!(
                    try_next_coordinate(component, [earlier, Uncertain(reason)].iter()),
                    Err(GeometryError::PlanarClassificationUnresolved(reason))
                );
            }
        }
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
    /// Discard that coordinate's tentative visits. If none suffice, return
    /// unsupported location so the caller can try joint projections.
    /// A refused local table or visit list interrupts the entire scan.
    pub(super) fn parameters_of(&self, point: &Point3) -> GeometryResult<CurveParameterLocation> {
        let SurfaceGeometry::RationalBezier(patch) = &self.surface.data.geometry else {
            unreachable!("tensor images retain rational Bézier tensors");
        };
        let (pullbacks, _) = tensor::displacement(patch, point)?;
        let vanishes = tensor::pullback_zero_test();
        let inverse = (Real::one() / &self.source_scale).map_err(GeometryError::Numeric)?;
        let offset = -&self.source_offset * &inverse;
        let spatial_domain = self.spatial_domain()?;
        'primary: for (primary, others) in [[1, 2], [0, 2], [0, 1]].into_iter().enumerate() {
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
                crate::reservation::push_geometry(&mut found, parameter)
            };
            for branch in &zeros.curves {
                let intersection = self.source.intersect_curve(branch)?;
                if try_next_coordinate(
                    !intersection.overlaps().is_empty()
                        || !intersection.parameter_components().is_empty(),
                    intersection.blockers().iter().map(|pair| pair.kind()),
                )? {
                    continue 'primary;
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

impl TensorCurve3 {
    /// Intersect complete source preimages of xy, xz and yz projections. An
    /// isolated parameter still has to reproduce the spatial point on the
    /// retained interval. Continuous components need projections covering all
    /// three axes and retain their source germs through the inverse affine map.
    /// An unsupported projection can yield to a later one. Other errors propagate,
    /// including refusal of a projection copy, visit buffer or component list.
    pub(super) fn mapped_parameters_of(
        &self,
        curve: &Curve3,
        point: &GeometricPoint3,
    ) -> GeometryResult<CurveParameterLocation> {
        let SurfaceGeometry::RationalBezier(patch) = &self.surface.data.geometry else {
            unreachable!("tensor images retain rational Bézier tensors");
        };
        let [x, y, z, weight] = &surface_point::tensor_coefficients(patch.homogeneous_controls()?)?;
        let coordinates = [x, y, z];
        let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
        let inverse = (Real::one() / &self.source_scale).map_err(GeometryError::Numeric)?;
        let offset = -&self.source_offset * &inverse;
        let mut accumulated = hypercurve::CurvePointLocations2::EntireCurve;
        let mut blocker = None;
        let mut covered_axes = 0u8;
        for (first, second) in [(0, 1), (0, 2), (1, 2)] {
            let query =
                point.projected_to_plane_frame(&Point3::origin(), &axes[first], &axes[second])?;
            let map = hypercurve::RationalMap2::new(
                [
                    tensor::copy_pullback(coordinates[first])?,
                    tensor::copy_pullback(coordinates[second])?,
                ],
                tensor::copy_pullback(weight)?,
            );
            let locations = match self.source.rational_image_point_locations(&map, &query) {
                Ok(locations) => locations,
                Err(hypercurve::ExactCurveError::Blocked(cause))
                    if cause.reason() == hypercurve::UncertaintyReason::Unsupported =>
                {
                    blocker = Some(GeometryError::from(hypercurve::ExactCurveError::Blocked(
                        cause,
                    )));
                    continue;
                }
                Err(error) => return Err(error.into()),
            };
            covered_axes |= (1 << first) | (1 << second);
            accumulated = self
                .source
                .intersect_point_locations(&accumulated, &locations)?;
            let hypercurve::CurvePointLocations2::Locations(locations) = &accumulated else {
                continue;
            };
            let mut found: Vec<Parameter> = Vec::new();
            for location in locations {
                let parameter = Parameter::from_curve(&location.parameter()?)?
                    .affine_image(&inverse, &offset)?;
                if !curve.domain().contains(&parameter)?
                    || !curve.point_at(&parameter)?.coincides_with(point)?
                {
                    continue;
                }
                let mut index = 0;
                while index < found.len() && found[index].compare(&parameter)?.is_lt() {
                    index += 1;
                }
                if index == found.len() || !found[index].compare(&parameter)?.is_eq() {
                    crate::reservation::reserve_geometry_slot(&mut found)?;
                    found.insert(index, parameter);
                }
            }
            return Ok(if found.is_empty() {
                CurveParameterLocation::None
            } else {
                CurveParameterLocation::Parameters(found)
            });
        }
        if covered_axes == 0b111
            && let hypercurve::CurvePointLocations2::Components(components) = &accumulated
        {
            // Complete preimages for projections covering all three coordinates
            // prove the whole component, rather than selected endpoint samples.
            return parameter_components::spatial_components(
                components,
                &inverse,
                &offset,
                curve.domain(),
            );
        }
        if blocker.is_none() && matches!(accumulated, hypercurve::CurvePointLocations2::EntireCurve)
        {
            return Ok(CurveParameterLocation::EntireDomain);
        }
        Err(blocker.unwrap_or(GeometryError::UnsupportedParameterLocation))
    }
}

#[cfg(test)]
/// Reflected charts, folded inverse visits and failure recovery on the
/// original tensor and source selection.
mod tests {
    use super::*;
    /// Construct a half-integer control or parameter without rounding.
    fn half(n: i32) -> Real {
        (Real::from(n) / Real::from(2)).unwrap()
    }
    /// Lift the UV segment from (0,1/4) to (1,3/4) on S(u,v)=(u,v,uv).
    fn actual() -> TensorCurve3 {
        let points = (0..2)
            .map(|v| {
                (0..3)
                    .map(|u| Point3::new(half(u), v.into(), half(u) * Real::from(v)))
                    .collect()
            })
            .collect();
        TensorCurve3 {
            surface: Surface::rational_bezier(points, vec![vec![Real::one(); 3]; 2]).unwrap(),
            source: Curve2::from(
                hypercurve::LineSeg2::try_new(
                    hypercurve::Point2::new(0.into(), (Real::one() / Real::from(4)).unwrap()),
                    hypercurve::Point2::new(1.into(), (Real::from(3) / Real::from(4)).unwrap()),
                )
                .unwrap(),
            ),
            source_scale: Real::one(),
            source_offset: Real::zero(),
        }
    }
    /// Reverse the control columns and reflect the source's U coordinate.
    /// Reverse its traversal with the matching affine map. The optional z
    /// perturbation changes an interior control without moving either curve end.
    fn reflected(actual: &TensorCurve3, changed_interior: bool) -> TensorCurve3 {
        let SurfaceGeometry::RationalBezier(patch) = &actual.surface.data.geometry else {
            unreachable!()
        };
        let mut controls = patch.control_points.clone();
        let mut weights = patch.weights.clone();
        for row in &mut controls {
            row.reverse();
        }
        for row in &mut weights {
            row.reverse();
        }
        if changed_interior {
            controls[0][1].z += Real::one();
        }
        let reflect = hypercurve::Similarity2::try_from_real_affine(
            (-1).into(),
            0.into(),
            0.into(),
            1.into(),
            1.into(),
            0.into(),
        )
        .unwrap();
        TensorCurve3 {
            surface: Surface::rational_bezier(controls, weights).unwrap(),
            source: actual
                .source
                .transform_similarity(&reflect)
                .unwrap()
                .reversed()
                .unwrap(),
            source_scale: (-1).into(),
            source_offset: 1.into(),
        }
    }
    /// Exact denominator eight for independently derived visits and images.
    fn eighth(n: i32) -> Real {
        (Real::from(n) / Real::from(8)).unwrap()
    }

    /// Reflect x about 1 and double z without reparameterizing the source.
    fn reflection() -> Matrix4 {
        Matrix4::from_row_major([-1, 0, 0, 2, 0, 1, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1].map(Real::from))
    }

    /// The folded patch has x=(2u−1)² and z=v. Traverse its lower
    /// edge backwards with t=1−2s, so x=1/4 occurs at s=1/8 and 3/8.
    fn folded() -> (Curve3, Point3) {
        let points = (0..2)
            .map(|v| {
                [1, -1, 1]
                    .map(|x| Point3::new(x.into(), 0.into(), v.into()))
                    .to_vec()
            })
            .collect();
        let image = TensorCurve3 {
            surface: Surface::rational_bezier(points, vec![vec![Real::one(); 3]; 2]).unwrap(),
            source: Curve2::from(
                hypercurve::LineSeg2::try_new(
                    CurvePoint2::from_values(0, 0),
                    CurvePoint2::from_values(1, 0),
                )
                .unwrap(),
            )
            .reversed()
            .unwrap(),
            source_scale: (-2).into(),
            source_offset: Real::one(),
        };
        (
            Curve3::from_tensor_image(image).unwrap(),
            Point3::new(eighth(2), 0.into(), 0.into()),
        )
    }

    /// Check each spatial parameter and reproduce the common point without
    /// treating equal spatial positions as one parameter.
    fn both_visits(curve: &Curve3, point: &Point3, locus: CurveParameterLocation) {
        let CurveParameterLocation::Parameters(found) = locus else {
            panic!("two isolated visits")
        };
        assert_eq!(found.len(), 2);
        for (parameter, n) in found.iter().zip([1, 3]) {
            let expected = eighth(n);
            assert_eq!(
                parameter.compare(&expected.into()).unwrap(),
                Ordering::Equal
            );
            assert!(
                curve
                    .point_at(parameter)
                    .unwrap()
                    .coincides_with(&point.clone().into())
                    .unwrap()
            );
        }
    }

    /// Reject a partial first inverse and recover both visits on the same inputs.
    #[test]
    fn tensor_visit_storage_retry() {
        let (curve, point) = folded();
        let run = || curve.parameters_of(&point);
        both_visits(&curve, &point, run().unwrap());
        assert!(matches!(
            crate::reservation::with_refused_reservation::<Parameter, _>(0, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        ));
        both_visits(&curve, &point, run().unwrap());
    }

    /// Exercise the retained projection route directly even though the
    /// point also admits a represented inverse.
    #[test]
    fn mapped_tensor_visit_storage_retry() {
        let (curve, point) = folded();
        let CurveGeometry3::TensorImage(image) = &curve.data.geometry else {
            unreachable!()
        };
        let query = point.clone().into();
        let run = || image.mapped_parameters_of(&curve, &query);
        // After four coefficient grids the xy projection owns both
        // numerators and the weight. Refuse each grid and its last row.
        for skip in 4..7 {
            assert!(matches!(
                crate::reservation::with_refused_layout::<Vec<Real>, _>(Some(3), skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        for skip in [2, 5, 8] {
            assert!(matches!(
                crate::reservation::with_refused_layout::<Real, _>(Some(2), skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        both_visits(&curve, &point, run().unwrap());
        assert!(matches!(
            crate::reservation::with_refused_reservation::<Parameter, _>(0, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        ));
        both_visits(&curve, &point, run().unwrap());
    }

    /// Refuse a coefficient table before projection. Failure cannot certify
    /// absence of the query or remove one side of the fold on retry.
    #[test]
    fn tensor_polynomial_storage_retry() {
        let (curve, point) = folded();
        let run = || curve.parameters_of(&point);
        assert!(matches!(
            crate::reservation::with_refused_reservation::<Vec<Real>, _>(0, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        ));
        // One scratch line, then X, Y, Z, W, three weight copies
        // and the four residuals at the two distinct visits.
        use crate::reservation::with_refused_layout;
        assert!(matches!(
            with_refused_layout::<Real, _>(Some(3), 0, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        ));
        for skip in 0..11 {
            assert!(matches!(
                with_refused_layout::<Vec<Real>, _>(Some(3), skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        for skip in 0..4 {
            assert!(matches!(
                with_refused_layout::<Real, _>(Some(1), skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
            assert!(matches!(
                with_refused_layout::<Vec<Real>, _>(Some(1), skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        both_visits(&curve, &point, run().unwrap());
    }

    /// Reflect x in the plane x=1 and double z. Even with unequal weights
    /// the midpoint must use the original UV chart and both transformed rows.
    #[test]
    fn tensor_transform_storage_retry() {
        use crate::reservation::with_refused_layout;
        let mut image = actual();
        let SurfaceGeometry::RationalBezier(patch) = &image.surface.data.geometry else {
            unreachable!()
        };
        image.surface = Surface::rational_bezier(
            patch.control_points.clone(),
            vec![vec![1.into(), 2.into(), 3.into()]; 2],
        )
        .unwrap();
        let curve = Curve3::from_tensor_image(image).unwrap();
        let transform = reflection();
        let run = || curve.transformed(&transform);
        let refused = GeometryError::Numeric(hyperreal::Problem::Exhausted);
        assert_eq!(
            with_refused_layout::<Vec<Point3>, _>(Some(2), 0, run).unwrap_err(),
            refused
        );
        assert_eq!(
            with_refused_layout::<Vec<Real>, _>(Some(2), 0, run).unwrap_err(),
            refused
        );
        for skip in 0..2 {
            assert_eq!(
                with_refused_layout::<Point3, _>(Some(3), skip, run).unwrap_err(),
                refused
            );
            assert_eq!(
                with_refused_layout::<Real, _>(Some(3), skip, run).unwrap_err(),
                refused
            );
        }
        let result = run().unwrap();
        let expected = Point3::new(eighth(11), half(1), eighth(5));
        let at = half(1).into();
        assert!(
            result
                .point_at(&at)
                .unwrap()
                .coincides_with(&expected.clone().into())
                .unwrap()
        );
        let CurveParameterLocation::Parameters(found) = result.parameters_of(expected).unwrap()
        else {
            panic!("single visit")
        };
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].compare(&at).unwrap(), Ordering::Equal);
    }

    /// Pin point transforms and predicate dispatch for both inverse routes.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn tensor_inverse_dispatch() {
        use hyperreal::dispatch_trace;
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (curve, point) = folded();
            let CurveGeometry3::TensorImage(image) = &curve.data.geometry else {
                unreachable!()
            };
            let query = point.clone().into();
            let transform = reflection();
            dispatch_trace::reset();
            let measured = hypercurve::evaluate_under(policy, || {
                dispatch_trace::with_recording(|| {
                    (
                        curve.transformed(&transform).unwrap(),
                        curve.parameters_of(&point).unwrap(),
                        image.mapped_parameters_of(&curve, &query).unwrap(),
                    )
                })
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count(
                    "hyperlattice_matrix",
                    "helper",
                    "transform-vector4-point-affine-linear-diagonal"
                ),
                6
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                241
            );
            assert_eq!(
                trace.path_count("hypercurve", "point-polynomial-sign", "dispatch"),
                81
            );
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-parameter-sign",
                    "retained-interval-sign"
                ),
                14
            );
            let (transformed, first, second) = measured.certified().unwrap();
            assert!(transformed.tensor_geometry().is_some());
            both_visits(&curve, &point, first);
            both_visits(&curve, &point, second);
        }
    }

    /// Both comparison directions admit the reflected chart. Removing the
    /// compensating reversal breaks the spatial parameter law.
    #[test]
    fn reflected_tensor_charts_prove_the_whole_function_and_parameter_law() {
        let actual = actual();
        let reflected = reflected(&actual, false);
        assert!(actual.parameterization_equals(&reflected).unwrap());
        assert!(reflected.parameterization_equals(&actual).unwrap());
        let wrong = TensorCurve3 {
            source_scale: 1.into(),
            source_offset: 0.into(),
            ..reflected
        };
        assert!(!actual.parameterization_equals(&wrong).unwrap());
    }
    /// Independent evaluations agree at both ends of the perturbed curve and
    /// disagree at one half, which rules out identity of the parameterizations.
    #[test]
    fn reflected_tensor_endpoint_matches_do_not_certify_changed_interiors() {
        let actual = actual();
        let wrong = reflected(&actual, true);
        assert!(!actual.parameterization_equals(&wrong).unwrap());
        let actual = Curve3::from_tensor_image(actual).unwrap();
        let wrong = Curve3::from_tensor_image(wrong).unwrap();
        for t in [Real::zero(), Real::one()] {
            assert!(
                actual
                    .point_at(&t.clone().into())
                    .unwrap()
                    .coincides_with(&wrong.point_at(&t.into()).unwrap())
                    .unwrap()
            );
        }
        assert!(
            !actual
                .point_at(&half(1).into())
                .unwrap()
                .coincides_with(&wrong.point_at(&half(1).into()).unwrap())
                .unwrap()
        );
    }
}
