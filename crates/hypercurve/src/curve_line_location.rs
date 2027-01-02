//! Native line inverse queries retain the selected point's affine field.

use super::*;

/// Locate a selected point on a native line or its restriction. Check the
/// supporting line equation before recovering the parameter from a proved
/// nonzero coordinate delta. Clip to the active domain and reuse a matching
/// boundary parameter. A proved miss returns an empty location list. Other
/// carriers decline this dispatch. Undecided incidence or inversion can block.
/// A refused location row blocks the intersection for this curve family.
/// Check cancellation before reserving that row and before returning it.
/// Scalar operations can still allocate independently.
pub(super) fn selected_point_locations(
    curve: &Curve2,
    point: &CurvePoint2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurvePointLocations2>> {
    let source = curve
        .source_restriction()
        .map_or(curve, |(source, _, _)| source);
    let Some(CurveGeometry2::Line(line)) = source.geometry() else {
        return Ok(None);
    };
    let invalid =
        |cause| ExactCurveError::invalid(CurveOperation2::Intersection, curve.family(), cause);
    let decided = |result: CurveResult<Classification<std::cmp::Ordering>>| {
        ExactCurveError::decided(CurveOperation2::Intersection, result.map_err(invalid)?)
    };
    let empty = || Some(CurvePointLocations2::Locations(Vec::new()));
    let (dx, dy) = line.delta();
    // The original support equation is required before an affine coordinate
    // becomes an inverse parameter. Coordinate agreement alone is insufficient.
    if !decided(crate::bezier_offset::point_affine_form_order_to_real(
        point,
        &(-&dy),
        &dx,
        &(-&dy * line.start().x() + &dx * line.start().y()),
        policy,
    ))?
    .is_eq()
    {
        return Ok(empty());
    }
    let (a, b, origin) = if crate::classify::is_zero(&dx, policy) == Some(false) {
        (Real::one(), Real::zero(), line.start().x())
    } else if crate::classify::is_zero(&dy, policy) == Some(false) {
        (Real::zero(), Real::one(), line.start().y())
    } else {
        return Err(ExactCurveError::blocked(
            CurveOperation2::Intersection,
            curve.family(),
            UncertaintyReason::RealSign,
        ));
    };
    let inverse = (Real::one() / if a == Real::one() { &dx } else { &dy })
        .map_err(|error| invalid(error.into()))?;
    let parameter = ExactCurveError::decided(
        CurveOperation2::Intersection,
        crate::bezier_offset::point_affine_form_parameter(
            point,
            &[a * &inverse, b * &inverse, -origin * &inverse],
            policy,
        )
        .map_err(invalid)?,
    )?;
    let Some(parameter) =
        polynomial_curve_section::admit_line_parameter(curve, parameter, point, policy)?
    else {
        return Ok(empty());
    };
    let location = CurveLocation2::new(
        0,
        CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
        parameter,
    );
    let locations = ExactCurveError::decided_for(
        CurveOperation2::Intersection,
        curve.family(),
        crate::policy::classify_with_work(|| crate::storage::singleton(location)),
    )?;
    Ok(Some(CurvePointLocations2::Locations(locations)))
}

/// On the unit vertical the ordinate is the native parameter. A lost
/// result row must block the inverse even though incidence is known.
/// A parallel support with the same ordinate still has no preimage.
#[cfg(test)]
#[test]
fn selected_line_location_storage() {
    use crate::test_support::{point, strict_parameter};
    use crate::{LineSeg2, PredicatePolicy};
    let line = |x| Curve2::try_from(LineSeg2::try_new(point(x, 0), point(x, 1)).unwrap()).unwrap();
    let axis = line(0);
    let other = line(1);
    let alpha = CurveParameter2::from(BezierParameter2::Algebraic(strict_parameter(
        [-1, 1, 0, 0, 0, 1].map(Real::from).to_vec(),
        Real::zero(),
        Real::one(),
    )));
    let query = axis.point_at(&alpha).unwrap();
    assert!(query.coordinates().is_none());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let locate = |curve: &Curve2| {
            crate::evaluate_under(policy, || curve.point_locations(&query))
                .certified()
                .unwrap()
        };
        assert_eq!(
            crate::storage::refuse_workspace_for::<CurveLocation2, _>(1, || locate(&axis)),
            Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                CurveFamily2::Line,
                UncertaintyReason::StorageUnavailable
            ))
        );
        let token = crate::CancellationToken::new();
        let stopped = crate::evaluate_with_cancellable_budget(
            policy,
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let result = crate::storage::interrupt_workspace_for::<CurveLocation2, _>(
                    1,
                    0,
                    Some(token.clone()),
                    || axis.point_locations(&query),
                );
                assert_eq!(
                    result,
                    Err(ExactCurveError::blocked(
                        CurveOperation2::Intersection,
                        CurveFamily2::Line,
                        UncertaintyReason::BudgetExhausted
                    ))
                );
            },
        );
        assert_eq!(
            stopped.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let CurvePointLocations2::Locations(locations) = locate(&axis).unwrap() else {
            panic!("expected an isolated preimage")
        };
        let [location] = locations.as_slice() else {
            panic!("the line is injective")
        };
        assert_eq!(location.span_index(), 0);
        let parameter = location.parameter().unwrap();
        assert_eq!(
            parameter.compare(&alpha).unwrap(),
            std::cmp::Ordering::Equal
        );
        assert!(
            axis.point_at(&parameter)
                .unwrap()
                .coincides_with(&query)
                .unwrap()
        );
        assert_eq!(
            locate(&other),
            Ok(CurvePointLocations2::Locations(Vec::new()))
        );
    }
}
