//! Refuse the source, paired chain and final path buffers independently.
use super::*;
use crate::UncertaintyReason::StorageUnavailable;
use crate::test_support::{assert_same_point, point, ratio};

/// Select the midpoint of the line from (0, 0) to (4, 0). Clipping
/// its authored interval to [1/4, 3/4] keeps that same source visit.
/// Both representations need one fragment attributed to the line.
#[test]
fn source_splice() {
    let line = Curve2::try_from(LineSeg2::try_new(point(0, 0), point(4, 0)).unwrap()).unwrap();
    let op = CurveOperation2::Chamfer;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let restricted = line
            .restrict_authored_source(ratio(1, 4).into(), ratio(3, 4).into(), &policy)
            .unwrap();
        for source in [&line, &restricted] {
            let build = || {
                CornerSourceFragments2::new(
                    source,
                    CornerCut2 {
                        point: point(2, 0).into(),
                        parameter: Some(ratio(1, 2).into()),
                        placement: CornerPlacement2::Trim,
                    },
                    true,
                    false,
                    op,
                    &policy,
                )
            };
            let first = build().unwrap();
            assert_eq!(first.fragments.len(), 1);
            assert_eq!(
                crate::storage::refuse_workspace_for::<BezierSplitFragment2, _>(1, build).err(),
                Some(ExactCurveError::blocked(
                    op,
                    CurveFamily2::Line,
                    StorageUnavailable
                ))
            );
            let retry = build().unwrap();
            assert_eq!(retry.fragments, first.fragments);
            assert_eq!(retry.cut_index, 0);
            assert_same_point(&retry.cut.point, &point(2, 0).into(), &policy);
        }
    }
}

/// Force the retained reconstruction route on two adjacent lines.
/// The two source lists must join before either side is trimmed.
/// Then three fragments become three connected path pieces.
#[test]
fn retained_splice() {
    let path = CurvePath2::try_new(vec![
        LineSeg2::try_new(point(-4, 0), point(0, 0))
            .unwrap()
            .try_into()
            .unwrap(),
        LineSeg2::try_new(point(0, 0), point(0, 4))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            path.reconstruct_selected_chamfer(
                0,
                1,
                ChamferCorner2 {
                    previous: CornerCut2 {
                        parameter: Some(ratio(3, 4).into()),
                        point: point(-1, 0).into(),
                        placement: CornerPlacement2::Trim,
                    },
                    next: CornerCut2 {
                        parameter: Some(ratio(1, 4).into()),
                        point: point(0, 1).into(),
                        placement: CornerPlacement2::Trim,
                    },
                },
                None,
                None,
                &policy,
            )
        };
        let verify = || {
            let rebuilt = run().unwrap().unwrap();
            assert_eq!(rebuilt.curves().len(), 3);
            for (curve, (x, y)) in rebuilt.curves().iter().zip([(-4, 0), (-1, 0), (0, 1)]) {
                assert_same_point(&curve.start(), &point(x, y).into(), &policy);
            }
            assert_same_point(&rebuilt.end(), &point(0, 4).into(), &policy);
        };
        verify();
        let blocked =
            ExactCurveError::blocked_unattributed(CurveOperation2::Chamfer, StorageUnavailable);
        assert_eq!(
            crate::storage::interrupt_growth::<BezierSplitFragment2, _>(0, None, run).err(),
            Some(blocked.clone())
        );
        verify();
        assert_eq!(
            crate::storage::refuse_workspace_for::<BezierSplitFragment2, _>(3, run).err(),
            Some(blocked.clone())
        );
        verify();
        assert_eq!(
            crate::storage::refuse_workspace_for::<Curve2, _>(3, run).err(),
            Some(blocked)
        );
        verify();
    }
}
