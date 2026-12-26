//! Follow unproved chart relations and storage failures through subdivision.

use super::*;
use crate::events::tests::rectangle;
use crate::storage::with_refused_workspace;
use crate::test_support::{after_denial, terminally_unresolved_zero};
use crate::{ContourFragmentSet, CurveOperation2, ExactCurveError, ParamRange};

/// No invalid topology has been established if a strict chart comparison fails.
#[track_caller]
fn undecided<T: std::fmt::Debug>(result: CurveResult<T>) {
    assert_eq!(
        result.unwrap_err(),
        CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::Ordering
        }
    );
}

/// Neither the endpoints nor the order of interior markers can be assumed.
#[test]
fn undecided_split_evidence() {
    let zero = terminally_unresolved_zero();
    for params in [
        vec![zero.clone(), r!(1)],
        vec![r!(0), r!(1) + &zero],
        vec![r!(0), zero.clone(), r!(1)],
        vec![r!(0), r!(1 / 2), r!(1 / 2) + zero, r!(1)],
    ] {
        let markers = params
            .iter()
            .map(|param| SegmentSplitMarker {
                param: param.clone(),
                segment_index: 0,
                point: Point2::new(param.clone(), r!(0)),
            })
            .collect();
        undecided(ContourSplitMap::new(vec![params]));
        undecided(ContourSplitMarkers::new(vec![markers]));
    }
}

/// Shared interval endpoints require a decided comparison in either input order.
#[test]
fn undecided_fragment_ranges() {
    let source = rectangle(0, 0, 2, 1);
    let markers = ContourSplitMarkers::endpoints(&source).unwrap();
    let pieces = ContourFragmentSet::from_split_markers(&source, &markers).unwrap();
    let part = |a, b| {
        let mut piece = pieces.fragments()[0].clone();
        piece.source_range = ParamRange::new(a, b);
        piece
    };
    let middle = r!(1 / 2) + terminally_unresolved_zero();
    undecided(ContourFragmentSet::new(vec![part(
        terminally_unresolved_zero(),
        r!(1),
    )]));
    undecided(ContourFragmentSet::new(vec![part(
        r!(1 / 2),
        middle.clone(),
    )]));
    let mut pair = vec![part(r!(0), r!(1 / 2)), part(middle, r!(1))];
    undecided(ContourFragmentSet::new(pair.clone()));
    pair.reverse();
    undecided(ContourFragmentSet::new(pair));
}

/// Denial before checking the first bin also blocks the empty fragment set.
#[test]
fn denied_chart_admission() {
    after_denial(|| {
        let error = CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::BudgetExhausted,
        };
        assert_eq!(
            ContourSplitMap::new(vec![vec![r!(0), r!(1)]]).unwrap_err(),
            error
        );
        assert_eq!(ContourFragmentSet::new(Vec::new()).unwrap_err(), error);
    });
}

/// Failure to store a segment table cannot become an empty split map.
#[test]
fn split_table_layout() {
    let events = ContourIntersectionSet::default();
    assert_eq!(
        ContourSplitMap::from_intersections(usize::MAX, &events, ContourOperand::First)
            .unwrap_err(),
        storage(CurveOperation2::Arrangement)
    );
}

/// The requested buffer belongs to the operation across all segments.
fn storage(operation: CurveOperation2) -> ExactCurveError {
    ExactCurveError::blocked_unattributed(operation, UncertaintyReason::StorageUnavailable)
}

/// Replay foreign crossings, refusing the rollback log, marker bin and
/// point evidence. Neither marker order nor pending incidence can leak.
#[test]
fn refused_marker_insertions() {
    let source = rectangle(0, 0, 4, 4);
    let cutter = rectangle(1, -1, 3, 1);
    let events =
        ContourIntersectionSet::new(source.intersect_contour(&cutter).unwrap().into_events())
            .unwrap();
    let merge = |markers: &mut ContourSplitMarkers| {
        markers.merge_intersections(&events, ContourOperand::First)
    };
    for skip in 0..3 {
        let mut markers = ContourSplitMarkers::endpoints(&source).unwrap();
        let original = markers.clone();
        assert_eq!(
            with_refused_workspace(1, skip, || merge(&mut markers)).unwrap_err(),
            storage(CurveOperation2::Arrangement)
        );
        assert_eq!(markers, original);
        merge(&mut markers).unwrap();
        let pieces = ContourFragmentSet::from_split_markers(&source, &markers).unwrap();
        assert_eq!(pieces.len(), 6);
        for (piece, x) in pieces.fragments().iter().zip([1, 3, 4]) {
            assert_eq!(piece.segment.end(), &Point2::from_values(x, 0));
        }
    }
}

/// Even an unsplit contour needs a complete fragment row before publication.
#[test]
fn refused_fragment_row() {
    let source = rectangle(0, 0, 4, 4);
    let markers = ContourSplitMarkers::endpoints(&source).unwrap();
    let query = || ContourFragmentSet::from_split_markers(&source, &markers);
    assert_eq!(
        with_refused_workspace(4, 0, query).unwrap_err(),
        storage(CurveOperation2::Subdivision)
    );
    let retry = query().unwrap();
    assert_eq!(retry.len(), source.len());
    for (piece, segment) in retry.fragments().iter().zip(source.segments()) {
        assert_eq!(&piece.segment, segment);
        assert_eq!(piece.source_range, ParamRange::new(r!(0), r!(1)));
    }
}

/// Refuse the segment table and each endpoint pair independently on
/// both public paths. Check borrowed visits against the source after retry.
#[test]
fn checked_endpoint_rows() {
    let source = rectangle(0, 0, 4, 4);
    let markers = || ContourSplitMarkers::endpoints(&source);
    let map = || ContourSplitMap::endpoints(source.len());
    let refused = storage(CurveOperation2::Arrangement);
    for (len, skip) in [(4, 0), (2, 0), (2, 1), (2, 2), (2, 3)] {
        assert_eq!(
            with_refused_workspace(len, skip, markers).unwrap_err(),
            refused
        );
        assert_eq!(with_refused_workspace(len, skip, map).unwrap_err(), refused);
    }
    let denied = ExactCurveError::blocked_unattributed(
        CurveOperation2::Arrangement,
        UncertaintyReason::BudgetExhausted,
    );
    after_denial(|| {
        assert_eq!(markers().unwrap_err(), denied);
        assert_eq!(map().unwrap_err(), denied);
        assert_eq!(ContourSplitMap::endpoints(0).unwrap_err(), denied);
    });
    let markers = markers().unwrap();
    let map = map().unwrap();
    assert_eq!(markers.markers().count(), 8);
    assert_eq!(map.parameters().count(), 8);
    for (position, (marker, (index, param))) in markers
        .markers()
        .rev()
        .zip(map.parameters().rev())
        .enumerate()
    {
        let visit = 7 - position;
        assert_eq!(index, visit / 2);
        assert_eq!(marker.segment_index, index);
        assert_eq!(param, &Real::from((visit % 2) as u8));
        assert_eq!(&marker.param, param);
        let edge = &source.segments()[index];
        assert_eq!(
            &marker.point,
            if visit % 2 == 0 {
                edge.start()
            } else {
                edge.end()
            }
        );
        assert!(std::ptr::eq(marker, &markers.segments()[index][visit % 2]));
        assert!(std::ptr::eq(param, &map.segments()[index][visit % 2]));
    }
    assert_eq!(
        ContourSplitMap::endpoints(0).unwrap().parameters().next(),
        None
    );
    assert!(ContourSplitMap::endpoints(0).unwrap().is_empty());
    assert_eq!(ContourSplitMap::endpoints(usize::MAX).unwrap_err(), refused);
}

/// Refuse the undo record and the parameter row separately. The two
/// crossings insert at the same position in reverse traversal order.
#[test]
fn refused_parameter_insertions() {
    let source = rectangle(0, 0, 4, 4);
    let events = source.intersect_contour(&rectangle(1, -1, 3, 1)).unwrap();
    let merge = |map: &mut ContourSplitMap| map.merge_intersections(&events, ContourOperand::First);
    for skip in 0..2 {
        let mut map = ContourSplitMap::endpoints(4).unwrap();
        let original = map.clone();
        assert_eq!(
            with_refused_workspace(1, skip, || merge(&mut map)).unwrap_err(),
            storage(CurveOperation2::Arrangement)
        );
        assert_eq!(map, original);
        merge(&mut map).unwrap();
        assert_eq!(
            map.params_for_segment(0).unwrap(),
            [r!(0), r!(1 / 4), r!(3 / 4), r!(1)]
        );
    }
}

/// Deny the last reservation after both new markers were inserted.
/// Keep the earlier pending evidence and validate all four points on retry.
#[test]
fn pending_evidence_commits_with_bins() {
    let source = rectangle(0, 0, 8, 4);
    let supplied = |a, b| {
        ContourIntersectionSet::new(
            source
                .intersect_contour(&rectangle(a, -1, b, 1))
                .unwrap()
                .into_events(),
        )
        .unwrap()
    };
    let first = supplied(1, 2);
    let second = supplied(5, 6);
    let mut markers = ContourSplitMarkers::endpoints(&source).unwrap();
    markers
        .merge_intersections(&first, ContourOperand::First)
        .unwrap();
    markers.pending.shrink_to_fit();
    let original = markers.clone();
    let merge = |m: &mut ContourSplitMarkers| m.merge_intersections(&second, ContourOperand::First);
    assert_eq!(
        with_refused_workspace(2, 0, || merge(&mut markers)).unwrap_err(),
        storage(CurveOperation2::Arrangement)
    );
    assert_eq!(markers, original);
    merge(&mut markers).unwrap();
    assert_eq!(markers.pending.len(), 4);
    let fragments = ContourFragmentSet::from_split_markers(&source, &markers).unwrap();
    assert_eq!(fragments.len(), 8);
    for (part, x) in fragments.fragments().iter().zip([1, 2, 5, 6, 8]) {
        assert_eq!(part.segment.end(), &Point2::from_values(x, 0));
    }
}

/// Insert a supplied point on the first edge of the unit square at the
/// indicated chart coordinate. The point still needs an incidence check.
fn preview_cut(param: Real, point: Point2) -> (Contour2, ContourSplitMarkers) {
    let source = rectangle(0, 0, 1, 1);
    let mut bins = ContourSplitMarkers::endpoints(&source)
        .unwrap()
        .segment_markers;
    bins[0].insert(
        1,
        SegmentSplitMarker {
            segment_index: 0,
            param,
            point,
        },
    );
    (source, ContourSplitMarkers::new(bins).unwrap())
}

/// A preview tolerance can admit the start point a second time at a
/// positive parameter. Do not publish the collapsed chord or omit its range.
#[test]
fn preview_rejects_collapsed_line_cut() {
    let (source, markers) = preview_cut(r!(1 / 1024), pt!(0, 0));
    for preview in [
        crate::CurvePreviewOptions::try_strict(0.001, 0.0).unwrap(),
        crate::CurvePreviewOptions::try_approximate_512(0.0, 0.001).unwrap(),
    ] {
        let result = preview.evaluate(|| ContourFragmentSet::from_split_markers(&source, &markers));
        assert!(
            matches!(result, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Unsupported)
        );
    }
}

/// A displaced preview vertex bends the two chords. Neither lies on the
/// original horizontal support, even when the displacement is admissible.
#[test]
fn preview_chords_use_their_own_support() {
    let point = Point2::new(r!(1 / 2), r!(1 / 1024));
    let (source, markers) = preview_cut(r!(1 / 2), point.clone());
    let split = || ContourFragmentSet::from_split_markers(&source, &markers);
    assert!(split().is_err());
    let preview = crate::CurvePreviewOptions::try_strict(0.001, 0.0).unwrap();
    let pieces = preview.evaluate(split).unwrap();
    assert_eq!(pieces.len(), 5);
    assert_eq!(pieces.fragments()[0].segment.end(), &point);
    assert_eq!(pieces.fragments()[1].segment.start(), &point);
    let crate::Segment2::Line(parent) = &source.segments()[0] else {
        unreachable!()
    };
    for part in &pieces.fragments()[..2] {
        let crate::Segment2::Line(chord) = &part.segment else {
            unreachable!()
        };
        assert!(!chord.shares_support_line(parent));
        assert_eq!(chord.directed_support_delta(), chord.delta());
    }
}

/// The vertical displacement is representable in binary64 but its
/// square rounds to zero. A zero or smaller tolerance must still reject it.
#[test]
fn preview_line_residual_underflow() {
    let delta = r!(2).powi_i64(-600).unwrap();
    let (source, markers) = preview_cut(r!(1 / 2), Point2::new(r!(1 / 2), delta));
    let split = || ContourFragmentSet::from_split_markers(&source, &markers);
    for tolerance in [0.0, 2.0_f64.powi(-601)] {
        let preview = crate::CurvePreviewOptions::try_strict(tolerance, 0.0).unwrap();
        assert!(
            matches!(preview.evaluate(split), Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Unsupported)
        );
    }
    let exact = crate::CurvePreviewOptions::try_strict(2.0_f64.powi(-600), 0.0).unwrap();
    assert_eq!(exact.evaluate(split).unwrap().len(), 5);
}
