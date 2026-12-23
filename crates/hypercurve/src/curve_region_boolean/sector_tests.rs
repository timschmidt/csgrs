//! Exercise the departure order of two lobes touching at their common origin.

use super::*;
use crate::test_support::{certified, point as p};

/// The upper and lower parabolas have the same outgoing tangent, opposite
/// signed curvature and opposite loop orientations. A refused order proof
/// must stop winding selection even when other side probes could succeed.
#[test]
fn tangent_lobes_need_curvature_before_winding() {
    let paths = [2, -2].map(|y| {
        crate::CurvePath2::try_new(vec![
            crate::QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, y)).into(),
            crate::LineSeg2::try_new(p(2, y), p(0, y)).unwrap().into(),
            crate::LineSeg2::try_new(p(0, y), p(0, 0)).unwrap().into(),
        ])
        .unwrap()
    });
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let raw = CurveRegion2::try_from_boundary_paths_raw(&paths, &policy).unwrap();
        let context = CurveRegionBooleanContext::try_new_unary(&raw, &policy).unwrap();
        let topology = context.build_split_topology().unwrap();
        let select = || context.regularized_fragment_actions(&topology, None);
        // Each quadratic needs controls, weights, homogeneous controls
        // and three power rows to evaluate its two derivatives.
        let reason = UncertaintyReason::StorageUnavailable;
        // Each ray then needs a two-slot derivative result.
        for (len, skip) in (0..12).map(|n| (3, n)).chain([(2, 0), (2, 1)]) {
            assert_eq!(
                crate::storage::with_refused_workspace(len, skip, select).unwrap_err(),
                ExactCurveError::blocked_pair(
                    CurveOperation2::Boolean,
                    CurveFamily2::QuadraticBezier,
                    CurveFamily2::QuadraticBezier,
                    reason
                ),
                "length {len}, row {skip}"
            );
        }
        // The outgoing ray and winding tables belong to the whole vertex.
        for skip in 0..2 {
            assert_eq!(
                crate::storage::with_refused_workspace(4, skip, select).unwrap_err(),
                ExactCurveError::blocked_unattributed(CurveOperation2::Boolean, reason)
            );
        }
        let selection = select().unwrap();
        use RegionFragmentAction::{Keep, KeepReversed};
        assert_eq!(
            selection.actions,
            [
                [Keep],
                [Keep],
                [Keep],
                [KeepReversed],
                [KeepReversed],
                [KeepReversed]
            ]
        );
        let region = certified(
            CurveRegion2::try_from_boundary_paths_with_policy(&paths, FillRule::NonZero, &policy)
                .unwrap(),
        );
        assert_eq!(region.boundary_loops().len(), 2);
        use RegionPointLocation::{Boundary, Inside, Outside};
        for (x, y, expected) in [
            (0, 0, Boundary),
            (1, 1, Inside),
            (1, -1, Inside),
            (1, 0, Outside),
        ] {
            let outcome = region
                .classify_point_with_policy(&p(x, y).into(), &policy)
                .unwrap();
            assert_eq!(certified(outcome), Classification::Decided(expected));
        }
        // A straight ray merges its sides with an identical ray, never
        // creating a successor sector between the two traversals.
        let offsets = [0, 1, 2, 3, 4, 5];
        let sectors = |incident: &[(usize, usize, bool)]| {
            regularized_incident_ray_sectors(incident, &topology, &offsets, &context)
        };
        let merged = || sectors(&[(1, 0, true), (1, 0, true)]);
        for skip in 0..3 {
            assert_eq!(
                crate::storage::with_refused_workspace(2, skip, merged).err(),
                Some(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Boolean,
                    reason
                ))
            );
        }
        let links = merged().unwrap().unwrap();
        assert!(!links.distinct);
        assert_eq!(links.winding_links, [(3, 2), (2, 2), (3, 3)]);
        let two = || sectors(&[(0, 0, true), (2, 0, false)]);
        assert_eq!(
            crate::storage::with_refused_workspace(2, 0, two).err(),
            Some(ExactCurveError::blocked_unattributed(
                CurveOperation2::Boolean,
                reason
            ))
        );
        let links = two().unwrap().unwrap();
        assert!(links.distinct);
        assert_eq!(links.winding_links, [(1, 5), (4, 0)]);
        crate::test_support::after_denial(|| {
            assert_eq!(
                two().err(),
                Some(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Boolean,
                    UncertaintyReason::BudgetExhausted
                ))
            )
        });
    }
}
