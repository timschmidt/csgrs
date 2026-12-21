//! Independent contact fixtures and cross-checks against the predicate owner.
use hyperphysics::{
    AabbContactReport3, AxisAlignedBox3, ContactClassification, ContactMaterial, PhysicsError,
    Real, Vector3,
};
use proptest::prelude::*;

/// Lift a small signed integer exactly.
fn r(value: i32) -> Real {
    value.into()
}

/// Build a vector from exact integer coordinates.
fn v(x: i32, y: i32, z: i32) -> Vector3 {
    Vector3::new([r(x), r(y), r(z)])
}

/// Copy fixture coordinates into a predicate point for the cross-check.
fn p(vector: &Vector3) -> hyperlimit::Point3 {
    hyperlimit::Point3::new(vector[0].clone(), vector[1].clone(), vector[2].clone())
}

/// Reject negative friction and restitution greater than one.
#[test]
fn contact_material_rejects_invalid_coefficients() {
    assert_eq!(
        ContactMaterial::new("bad-friction", r(-1), Real::zero()).unwrap_err(),
        PhysicsError::NegativeFrictionCoefficient
    );
    assert_eq!(
        ContactMaterial::new("bad-restitution", Real::zero(), r(2)).unwrap_err(),
        PhysicsError::InvalidRestitutionCoefficient
    );
}

/// Check separation, face contact and penetration for translated boxes.
#[test]
fn aabb_contact_distinguishes_separated_touching_and_intersecting() {
    let left = AxisAlignedBox3::new(v(0, 0, 0), v(2, 2, 2)).unwrap();
    let separated = AxisAlignedBox3::new(v(3, 0, 0), v(4, 2, 2)).unwrap();
    let touching = AxisAlignedBox3::new(v(2, 0, 0), v(4, 2, 2)).unwrap();
    let intersecting = AxisAlignedBox3::new(v(1, 0, 0), v(4, 2, 2)).unwrap();

    assert_eq!(
        AabbContactReport3::classify(&left, &separated)
            .unwrap()
            .classification,
        ContactClassification::Separated
    );
    assert_eq!(
        AabbContactReport3::classify(&left, &touching)
            .unwrap()
            .classification,
        ContactClassification::Touching
    );
    let report = AabbContactReport3::classify(&left, &intersecting).unwrap();
    assert_eq!(report.classification, ContactClassification::Intersecting);
    assert_eq!(report.overlaps, [r(1), r(2), r(2)]);
    assert_eq!(report.minimum_overlap_axis, Some(0));

    let zero_extent = AxisAlignedBox3::new(v(1, 1, 1), v(1, 1, 1)).unwrap();
    assert_eq!(
        AabbContactReport3::classify(&left, &zero_extent)
            .unwrap()
            .classification,
        ContactClassification::Touching
    );
}

proptest! {
    /// Any positive integer gap along X separates the two closed boxes.
    #[test]
    fn generated_separated_boxes_are_certified_separated(gap in 1_i32..1000) {
        let left = AxisAlignedBox3::new(v(0, 0, 0), v(10, 10, 10)).unwrap();
        let right = AxisAlignedBox3::new(v(10 + gap, 0, 0), v(20 + gap, 10, 10)).unwrap();

        let report = AabbContactReport3::classify(&left, &right).unwrap();

        prop_assert_eq!(report.classification, ContactClassification::Separated);
    }

    /// Integer offsets smaller than the side length preserve positive overlap.
    #[test]
    fn generated_overlapping_unit_boxes_are_not_separated(offset in -9_i32..10) {
        let left = AxisAlignedBox3::new(v(0, 0, 0), v(10, 10, 10)).unwrap();
        let right = AxisAlignedBox3::new(v(offset, 0, 0), v(offset + 10, 10, 10)).unwrap();

        let report = AabbContactReport3::classify(&left, &right).unwrap();

        prop_assert_ne!(report.classification, ContactClassification::Separated);
    }

    /// Include zero extents when comparing the report with the strict interval predicate.
    #[test]
    fn generated_contact_classification_matches_hyperlimit(
        minima in prop::array::uniform6(-8_i32..=8),
        extents in prop::array::uniform6(0_i32..=8),
    ) {
        let left = AxisAlignedBox3::new(
            v(minima[0], minima[1], minima[2]),
            v(
                minima[0] + extents[0],
                minima[1] + extents[1],
                minima[2] + extents[2],
            ),
        ).unwrap();
        let right = AxisAlignedBox3::new(
            v(minima[3], minima[4], minima[5]),
            v(
                minima[3] + extents[3],
                minima[4] + extents[4],
                minima[5] + extents[5],
            ),
        ).unwrap();
        let report = AabbContactReport3::classify(&left, &right).unwrap();
        let reference = hyperlimit::classify_aabb3_intersection(
            &p(&left.min),
            &p(&left.max),
            &p(&right.min),
            &p(&right.max),
            hyperlimit::PredicatePolicy::STRICT,
        ).value().unwrap();
        let reference = match reference {
            hyperlimit::Aabb3Intersection::Disjoint => ContactClassification::Separated,
            hyperlimit::Aabb3Intersection::Touching => ContactClassification::Touching,
            hyperlimit::Aabb3Intersection::Overlapping => ContactClassification::Intersecting,
        };

        prop_assert_eq!(report.classification, reference);
    }
}

/// Public corner mutation must invalidate the box for every query, even if another axis separates it.
#[test]
fn mutated_reversed_bounds_fail_before_reporting_contact_or_support() {
    let other = AxisAlignedBox3::new(v(3, 3, 3), v(7, 7, 7)).unwrap();
    let mut changed = AxisAlignedBox3::new(v(2, 2, 2), v(8, 8, 8)).unwrap();
    std::mem::swap(&mut changed.min[0], &mut changed.max[0]);
    for (left, right) in [(&changed, &other), (&other, &changed)] {
        assert_eq!(
            AabbContactReport3::classify(left, right),
            Err(PhysicsError::InvalidAxisAlignedBox)
        );
        assert_eq!(
            left.certified_disjoint(right),
            Err(PhysicsError::InvalidAxisAlignedBox)
        );
    }
    assert_eq!(
        changed.classify_point(&v(4, 4, 4)),
        Err(PhysicsError::InvalidAxisAlignedBox)
    );
    assert_eq!(
        changed.support_map(v(1, 0, 0)),
        Err(PhysicsError::InvalidAxisAlignedBox)
    );
    assert_eq!(
        hyperphysics::gjk_query_3d(&changed, &other),
        Err(PhysicsError::InvalidAxisAlignedBox)
    );
    let far = AxisAlignedBox3::new(v(0, 20, 0), v(9, 21, 9)).unwrap();
    assert_eq!(
        changed.certified_disjoint(&far),
        Err(PhysicsError::InvalidAxisAlignedBox)
    );
    changed.min[0] = r(1);
    assert_eq!(
        changed.support_map(v(1, 0, 0)).unwrap().support_point[0],
        r(2)
    );
}

/// Containment measures opposing-face travel. Collapsed boxes can touch with positive travel.
#[test]
fn containment_reports_face_distances_and_first_minimum_axis() {
    let outer = AxisAlignedBox3::new(v(0, 0, 0), v(10, 10, 10)).unwrap();
    for (inner, class, axis, distances) in [
        (
            AxisAlignedBox3::new(v(4, 4, 4), v(6, 6, 6)).unwrap(),
            ContactClassification::Intersecting,
            Some(0),
            [6, 6, 6],
        ),
        (
            AxisAlignedBox3::new(v(5, 4, 4), v(5, 6, 6)).unwrap(),
            ContactClassification::Touching,
            None,
            [5, 6, 6],
        ),
    ] {
        for (left, right) in [(&outer, &inner), (&inner, &outer)] {
            let report = AabbContactReport3::classify(left, right).unwrap();
            assert_eq!(report.classification, class);
            assert_eq!(report.minimum_overlap_axis, axis);
            assert_eq!(report.overlaps, distances.map(r));
        }
    }
}

/// An unresolved ordering of the current public bounds propagates before a support or contact claim.
#[test]
fn undecided_bounds_are_distinct_from_proved_reversal() {
    let x = Real::e();
    let y = Real::one();
    let angle_sum_zero = (&x + &y).sin() - x.clone().sin() * y.clone().cos() - x.cos() * y.sin();
    let mut bounds = AxisAlignedBox3::new(v(0, 0, 0), v(1, 1, 1)).unwrap();
    bounds.max[0] = angle_sum_zero;
    assert_eq!(
        bounds.support_map(v(1, 0, 0)),
        Err(PhysicsError::UnknownShapeQuery)
    );
    assert_eq!(
        AabbContactReport3::classify(&bounds, &bounds),
        Err(PhysicsError::UnknownShapeQuery)
    );
}

/// A valid singleton can stop its enclosing solver budget while returning
/// a support. No complete distance or pending simplex may then escape the query.
#[test]
fn gjk_checks_denial_before_support_and_at_publication() {
    use hyperphysics::{
        ExactSupportMap3, GjkConfig3, GjkTermination3, PhysicsResult, gjk_query_3d_with_config,
    };
    use hypersolve::work_budget::{
        self, BudgetExceeded, CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    use std::{cell::Cell, error::Error};

    /// A singleton at the origin that interrupts one selected support call.
    struct Origin<'a> {
        /// Counts requests even if the caller has already cancelled.
        calls: Cell<usize>,
        /// One-based request that triggers the stop, or zero for cancelled entry.
        stop: usize,
        /// Select resource refusal or cooperative cancellation.
        limit: bool,
        /// The token on the active work frame.
        token: &'a CancellationToken,
    }
    impl ExactSupportMap3 for Origin<'_> {
        /// The origin maximizes every direction on a singleton.
        fn support_point_exact(&self, _: &Vector3) -> PhysicsResult<Vector3> {
            self.calls.set(self.calls.get() + 1);
            if self.calls.get() == self.stop {
                if self.limit {
                    work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
                } else {
                    self.token.cancel();
                }
            }
            Ok(v(0, 0, 0))
        }
    }

    let other = AxisAlignedBox3::new(v(3, 4, 0), v(3, 4, 0)).unwrap();
    for (stop, max_iterations, limit) in [(2, 1, false), (1, 0, false), (0, 1, false), (2, 1, true)]
    {
        let token = CancellationToken::new();
        let point = Origin {
            calls: Cell::new(0),
            stop,
            limit,
            token: &token,
        };
        let config = GjkConfig3 {
            max_iterations,
            ..Default::default()
        };
        let mut inner = None;
        let outcome = with_cancellable_budget(WorkBudget::ZERO, &token, || {
            if stop == 0 {
                token.cancel();
            }
            inner = Some(gjk_query_3d_with_config(&point, &other, config));
        });
        let receipt = outcome.result.unwrap_err();
        assert_eq!(
            receipt.kind(),
            if limit {
                WorkKind::RootRefinement
            } else {
                WorkKind::Cancellation
            }
        );
        let error = inner.unwrap().expect_err("denied query published a report");
        assert_eq!(
            error
                .source()
                .and_then(|e| e.downcast_ref::<BudgetExceeded>()),
            Some(&receipt)
        );
        assert_eq!(error, PhysicsError::GjkWorkDenied(receipt));
        assert_eq!(point.calls.get(), stop);
        let retry = hyperphysics::gjk_query_3d(&point, &other).unwrap();
        assert_eq!(retry.termination, GjkTermination3::RepeatedSupport);
        assert_eq!(retry.distance, Some(r(5)));
    }
}
