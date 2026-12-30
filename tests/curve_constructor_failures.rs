//! Construction failure is distinct from a successfully represented empty set.
#![cfg(feature = "curve")]

#[path = "support/uncertainty.rs"]
mod uncertainty;

use csgrs::{GeometryContext, Real, adapter::RawCurveRegion, curve};
use std::error::Error;

/// Checks the legacy zero identity, then returns an independent strict-undecided zero witness.
fn unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one())
}

#[test]
/// Checks negative square, rectangle and circle dimensions remain adapter failures.
fn negative_dimensions_fail_through_the_public_adapter() {
    assert!(RawCurveRegion::square(-Real::one(), GeometryContext::STRICT).is_err());
    assert!(
        RawCurveRegion::rectangle(Real::one(), -Real::one(), GeometryContext::STRICT).is_err()
    );
    assert!(RawCurveRegion::circle(-Real::one(), 4, GeometryContext::STRICT).is_err());
}

#[test]
/// Checks the scalar adapter rejects an unresolved square dimension instead of returning empty.
fn undecided_dimensions_do_not_become_empty_regions() {
    assert!(RawCurveRegion::square(unresolved_zero(), GeometryContext::STRICT).is_err());
}

/// The empty profile still depends on deciding whether the angle is a full
/// turn. An approximate decision qualifies the empty mesh and its receipt,
/// and cannot make the same decision available to a subsequent strict call.
#[test]
fn empty_revolution_keeps_an_uncertain_full_turn_decision() {
    use csgrs::{GeometryCertainty, errors::ValidationError};
    let empty = curve::empty();
    let angle = Real::from(360) + unresolved_zero();
    for revolve in [curve::revolve, curve::revolve_solid] {
        let run = |context| revolve(&empty, angle.clone(), 4, context);
        let strict = || {
            assert!(matches!(
                run(GeometryContext::STRICT),
                Err(ValidationError::PredicateUndecided {
                    predicate: "revolution angle magnitude",
                    ..
                })
            ));
        };
        strict();
        let outcome = run(GeometryContext::APPROXIMATE_512).unwrap();
        assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
        assert!(outcome.value.positions.is_empty() && outcome.value.triangles.is_empty());
        let evidence = outcome.value.construction_evidence();
        assert!(evidence.source_history_missing());
        assert!(evidence.approximate_512_consumed());
        strict();
    }
}

#[test]
/// Checks a zero width does not mask a negative or undecided rectangle height.
fn degenerate_dimensions_do_not_conceal_invalid_companions() {
    assert!(curve::rectangle(Real::zero(), -Real::one(), GeometryContext::STRICT).is_err());
    assert!(
        curve::rectangle(Real::zero(), unresolved_zero(), GeometryContext::STRICT).is_err()
    );
}

#[test]
/// Checks two-segment circles fail for both positive and zero radius.
fn invalid_resolution_fails_even_for_a_zero_radius() {
    for radius in [Real::one(), Real::zero()] {
        assert!(RawCurveRegion::circle(radius, 2, GeometryContext::STRICT).is_err());
    }
}

#[test]
/// Checks empty and two-point rings fail at adapter construction.
fn malformed_polygon_cannot_enter_a_downstream_pipeline() {
    let points = [[Real::zero(), Real::zero()], [Real::one(), Real::zero()]];
    assert!(RawCurveRegion::polygon(&points, GeometryContext::STRICT).is_err());
    assert!(RawCurveRegion::polygon(&[], GeometryContext::STRICT).is_err());
}

#[test]
/// Requires an empty-ring failure to retain an underlying native error source.
fn native_polygon_cause_survives_the_modeling_wrapper() {
    let error = curve::polygon(&[], GeometryContext::STRICT).unwrap_err();
    assert!(
        error.source().is_some(),
        "native cause was flattened: {error:?}"
    );
}

#[test]
/// Checks representative invalid keyhole, ring, Reuleaux, crescent and clipped-circle inputs under both policies.
fn compound_constructors_reject_invalid_parameters() {
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        assert!(curve::keyhole(Real::one(), -Real::one(), Real::one(), 4, context).is_err());
        assert!(curve::ring(Real::one(), -Real::one(), 4, context).is_err());
        assert!(curve::reuleaux(4, Real::one(), 6, context).is_err());
        assert!(
            curve::crescent(Real::one(), Real::from(2), Real::zero(), 6, context).is_err()
        );
        assert!(
            curve::circle_with_keyway(Real::one(), 4, Real::from(2), Real::one(), context)
                .is_err()
        );
        assert!(curve::circle_with_flat(Real::one(), 4, Real::one(), context).is_err());
        assert!(curve::circle_with_two_flats(Real::one(), 4, Real::one(), context).is_err());
    }
}

#[test]
/// Checks overflowing rounded-rectangle sampling capacity is an error.
fn checked_compound_capacity_failure_is_not_successful_empty_geometry() {
    assert!(
        curve::rounded_rectangle(
            Real::from(4),
            Real::from(4),
            Real::one(),
            usize::MAX,
            GeometryContext::STRICT
        )
        .is_err()
    );
}

#[test]
/// Requires an unresolved keyhole radius to retain the `PredicateUndecided` variant.
fn undecided_compound_parameter_retains_a_typed_cause() {
    let error = curve::keyhole(
        unresolved_zero(),
        Real::one(),
        Real::one(),
        4,
        GeometryContext::STRICT,
    )
    .unwrap_err();
    assert!(
        matches!(
            error,
            csgrs::errors::ValidationError::PredicateUndecided { .. }
        ),
        "predicate cause was flattened: {error:?}"
    );
}

#[test]
/// Checks invalid, undecided and capacity failures retain their adapter cause, category and source.
///
/// Also checks an empty polygon directly reports native insufficient vertices.
fn failures_remain_structured_through_scalar_adapters() {
    use csgrs::{
        adapter::AdapterError,
        errors::{ValidationError, ValidationErrorKind},
    };
    for (result, kind) in [
        (
            RawCurveRegion::square(-Real::one(), GeometryContext::STRICT),
            ValidationErrorKind::InvalidInput,
        ),
        (
            RawCurveRegion::square(unresolved_zero(), GeometryContext::STRICT),
            ValidationErrorKind::Undecided,
        ),
        (
            RawCurveRegion::circle(Real::one(), usize::MAX, GeometryContext::STRICT),
            ValidationErrorKind::ResourceExhausted,
        ),
        (
            RawCurveRegion::polygon(&[], GeometryContext::STRICT),
            ValidationErrorKind::InvalidInput,
        ),
    ] {
        let error = result.unwrap_err();
        let AdapterError::Construction(cause) = &error else {
            panic!("lost cause: {error:?}");
        };
        assert_eq!(cause.kind(), kind);
        assert!(error.source().is_some());
    }
    assert!(matches!(
        curve::polygon(&[], GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
        Err(ValidationError::Curve(
            hypercurve::CurveError::InsufficientVertices
        ))
    ));
}

#[test]
/// Checks admitted collapses remain consumable through union, difference and extrusion.
///
/// Zero dimensions must not conceal invalid companions or overflowing resolution.
fn canonical_degeneracies_compose_and_invalid_companions_still_fail() {
    use hypercurve::BooleanOp;
    let unit = curve::square(Real::one(), GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    for region in [
        curve::square(Real::zero(), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
        curve::rectangle(Real::zero(), Real::one(), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
        curve::right_triangle(Real::one(), Real::zero(), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
        curve::circle(Real::zero(), 4, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
        curve::ellipse(Real::zero(), Real::one(), 4, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
        curve::regular_ngon(4, Real::zero(), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
        curve::rounded_rectangle(
            Real::zero(),
            Real::one(),
            Real::one(),
            2,
            GeometryContext::STRICT,
        )
        .and_then(csgrs::GeometryOutcome::require_certified),
        curve::circle_with_two_flats(Real::one(), 4, Real::zero(), GeometryContext::STRICT)
            .map(csgrs::GeometryOutcome::into_value),
    ] {
        let empty = region.unwrap();
        assert!(empty.is_empty());
        let restored = empty.boolean_region(&unit, BooleanOp::Union).unwrap();
        assert_eq!(restored.filled_area().unwrap(), Some(Real::one()));
        let removed = restored.boolean_region(&unit, BooleanOp::Difference).unwrap();
        let extruded =
            curve::try_extrude(&removed, Real::one(), GeometryContext::STRICT).unwrap();
        assert!(extruded.value.positions.is_empty() && extruded.value.triangles.is_empty());
    }
    assert!(curve::ellipse(Real::zero(), -Real::one(), 4, GeometryContext::STRICT).is_err());
    assert!(
        curve::right_triangle(Real::zero(), unresolved_zero(), GeometryContext::STRICT)
            .is_err()
    );
    assert!(
        curve::rounded_rectangle(
            Real::zero(),
            Real::one(),
            -Real::one(),
            2,
            GeometryContext::STRICT
        )
        .is_err()
    );
    assert!(curve::circle(Real::zero(), usize::MAX, GeometryContext::STRICT).is_err());
}

#[test]
/// Checks independent rational areas through triangulation and height-three extrusion.
///
/// Triangle determinant sums must retain area and signed volume, and extrusion
/// must pass indexed edge pairing. These scalar totals alone are not set equality.
fn exact_constructor_sets_survive_triangulation_and_extrusion() {
    let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
    for (region, area) in [
        (
            curve::rectangle(q(5, 3), q(7, 2), GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            q(35, 6),
        ),
        (
            curve::right_triangle(q(5, 3), q(7, 2), GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            q(35, 12),
        ),
        (
            curve::circle(Real::one(), 4, GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            Real::from(2),
        ),
        (
            curve::ellipse(Real::from(2), Real::from(4), 4, GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            Real::from(4),
        ),
    ] {
        assert_eq!(region.filled_area().unwrap(), Some(area.clone()));
        let flat = curve::try_triangulate(&region, GeometryContext::STRICT).unwrap();
        let twice_area = flat
            .value
            .triangles
            .iter()
            .fold(Real::zero(), |sum, triangle| {
                let [a, b, c] = triangle.indices().map(|i| &flat.value.positions[i]);
                sum + (&b.x - &a.x) * (&c.y - &a.y) - (&b.y - &a.y) * (&c.x - &a.x)
            });
        assert_eq!(twice_area, Real::from(2) * &area);
        let solid =
            curve::try_extrude(&region, Real::from(3), GeometryContext::STRICT).unwrap();
        assert!(solid.value.has_paired_indexed_edges().unwrap());
        let six_volume = solid
            .value
            .triangles
            .iter()
            .fold(Real::zero(), |sum, triangle| {
                let [a, b, c] = triangle
                    .indices()
                    .map(|i| solid.value.positions[i].to_vector());
                sum + a.dot(&b.cross(&c))
            });
        assert_eq!(six_volume, Real::from(18) * area);
    }
}

#[test]
/// Checks unresolved-zero collapse remains qualified and cannot certify later strict requests.
///
/// An exact unit square remains certified even when approximation is permitted.
fn approximate_selection_and_consumption_are_distinct_and_do_not_poison_strict_calls() {
    use csgrs::GeometryCertainty;
    for _ in 0..2 {
        assert!(curve::square(unresolved_zero(), GeometryContext::STRICT).is_err());
        let outcome =
            curve::square(unresolved_zero(), GeometryContext::APPROXIMATE_512).unwrap();
        assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
        assert!(outcome.value.is_empty());
        assert!(curve::square(unresolved_zero(), GeometryContext::STRICT).is_err());
        let exact = curve::square(Real::one(), GeometryContext::APPROXIMATE_512).unwrap();
        assert_eq!(exact.certainty, GeometryCertainty::Certified);
        assert_eq!(exact.value.filled_area().unwrap(), Some(Real::one()));
    }
}

#[test]
/// Requires circle and ellipse sample buffers larger than the byte limit to report capacity overflow.
fn representable_sample_count_with_unrepresentable_bytes_fails_before_allocation() {
    let count = isize::MAX as usize / std::mem::size_of::<[Real; 2]>() + 1;
    for result in [
        curve::circle(Real::one(), count, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
        curve::ellipse(Real::one(), Real::one(), count, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified),
    ] {
        assert!(matches!(
            result,
            Err(csgrs::errors::ValidationError::CapacityOverflow)
        ));
    }
}

/// A dimension equal to an unresolved symbolic zero needs the terminal
/// to collapse. Its receipt must survive even a certified empty identity.
#[test]
fn scalar_dimensions_qualify_zero_collapse_before_boolean_composition() {
    use csgrs::{GeometryCertainty, errors::ValidationError};
    let zero = unresolved_zero();
    let context = GeometryContext::APPROXIMATE_512;
    for result in [
        RawCurveRegion::square(zero.clone(), context),
        RawCurveRegion::rectangle(Real::zero(), zero.clone(), context),
        RawCurveRegion::circle(zero.clone(), 4, context),
    ] {
        let outcome = result.unwrap();
        assert!(outcome.value.native().is_empty());
        assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
        let composed = outcome
            .and_then(|region| {
                region.boolean(&RawCurveRegion::empty(), curve::BooleanOp::Union, context)
            })
            .unwrap();
        assert!(composed.value.native().is_empty());
        assert_eq!(
            composed.require_certified().unwrap_err(),
            ValidationError::ApproximateOutcome
        );
    }
    assert!(RawCurveRegion::square(zero, GeometryContext::STRICT).is_err());
}

/// An undecided dimension can collapse under the approximate policy.
/// Even a later certified empty identity cannot erase its receipt.
#[test]
fn native_square_keeps_zero_selection_through_union() {
    use csgrs::{
        GeometryCertainty,
        errors::{ValidationError, ValidationErrorKind},
    };
    let width = unresolved_zero();
    for policy in [
        GeometryContext::STRICT,
        GeometryContext::APPROXIMATE_512,
        GeometryContext::STRICT,
    ] {
        let built = curve::square(width.clone(), policy);
        if policy == GeometryContext::STRICT {
            assert_eq!(built.unwrap_err().kind(), ValidationErrorKind::Undecided);
            continue;
        }
        let square = built.unwrap();
        assert!(square.value.is_empty());
        assert_eq!(square.certainty, GeometryCertainty::Approximate512Consumed);
        let union = square
            .and_then(|region| {
                curve::boolean(
                    &region,
                    &curve::empty(),
                    curve::BooleanOp::Union,
                    GeometryContext::STRICT,
                )
            })
            .unwrap();
        assert!(union.value.is_empty());
        assert_eq!(
            union.require_certified(),
            Err(ValidationError::ApproximateOutcome)
        );
    }
}
