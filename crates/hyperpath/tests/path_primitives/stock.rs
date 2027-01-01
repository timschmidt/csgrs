//! Check support bounds, closed contacts and retained material after successive cuts.

use super::*;

/// Expand both corners by the specified margin. A near-edge footprint can cross the base
/// even when the original overhang fits.
#[test]
fn rectangular_support_footprint_expands_and_classifies_exactly() {
    let overhang = strict_new!(RectangularPocket; p(4, 4), p(6, 6)).unwrap();
    let base = strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap();
    let report = rectangular_support_footprint(
        overhang.clone(),
        base.clone(),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.overhang, overhang);
    assert_eq!(report.base, base);
    assert_eq!(report.xy_margin, r(1));
    assert_eq!(report.footprint.min(), &p(3, 3));
    assert_eq!(report.footprint.max(), &p(7, 7));
    assert_eq!(report.status, SupportFootprintStatus::ContainedInBase);

    let outside = rectangular_support_footprint(
        strict_new!(RectangularPocket; p(1, 1), p(3, 3)).unwrap(),
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        r(2),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(outside.footprint.min(), &p(-1, -1));
    assert_eq!(outside.status, SupportFootprintStatus::OutsideBase);
}

/// Reject a negative support margin before constructing a footprint.
#[test]
fn rectangular_support_footprint_rejects_negative_margin() {
    assert_eq!(
        rectangular_support_footprint(
            strict_new!(RectangularPocket; p(4, 4), p(6, 6)).unwrap(),
            strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
            r(-1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        SupportFootprintError::NegativeMargin
    );
}

/// A positive overlap retains its rectangle and edge contact retains its segment. Only
/// the separated pair has no intersection.
#[test]
fn rectangular_region_intersection_classifies_disjoint_touching_and_overlap() {
    let overlap = intersect_rectangular_regions(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(4, 3), p(12, 8)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(overlap.relation, RectangularRegionRelation::AreaOverlap);
    assert_eq!(overlap.intersection.as_ref().unwrap().min(), &p(4, 3));
    assert_eq!(overlap.intersection.as_ref().unwrap().max(), &p(10, 8));

    let touching = intersect_rectangular_regions(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(10, 2), p(12, 8)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(touching.relation, RectangularRegionRelation::Touching);
    assert_eq!(touching.intersection.as_ref().unwrap().min(), &p(10, 2));
    assert_eq!(touching.intersection.as_ref().unwrap().max(), &p(10, 8));

    let disjoint = intersect_rectangular_regions(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(11, 2), p(12, 8)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(disjoint.relation, RectangularRegionRelation::Disjoint);
    assert!(disjoint.intersection.is_none());
}

/// Check all four remainder strips around an interior cut. Full coverage leaves none and
/// edge-only contact preserves the entire subject.
#[test]
fn rectangular_region_difference_emits_positive_area_remainder_pieces() {
    let difference = subtract_rectangular_region(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(3, 4), p(7, 8)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(difference.relation, RectangularRegionRelation::AreaOverlap);
    assert_eq!(difference.intersection.as_ref().unwrap().min(), &p(3, 4));
    assert_eq!(difference.intersection.as_ref().unwrap().max(), &p(7, 8));
    assert_eq!(difference.remainder.len(), 4);
    assert_eq!(difference.remainder[0].min(), &p(0, 0));
    assert_eq!(difference.remainder[0].max(), &p(3, 10));
    assert_eq!(difference.remainder[1].min(), &p(7, 0));
    assert_eq!(difference.remainder[1].max(), &p(10, 10));
    assert_eq!(difference.remainder[2].min(), &p(3, 0));
    assert_eq!(difference.remainder[2].max(), &p(7, 4));
    assert_eq!(difference.remainder[3].min(), &p(3, 8));
    assert_eq!(difference.remainder[3].max(), &p(7, 10));

    let covered = subtract_rectangular_region(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(-1, -1), p(11, 11)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(covered.relation, RectangularRegionRelation::AreaOverlap);
    assert!(covered.remainder.is_empty());

    let touching = subtract_rectangular_region(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(10, 0), p(12, 10)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(touching.relation, RectangularRegionRelation::Touching);
    assert_eq!(touching.remainder.len(), 1);
    assert_eq!(touching.remainder[0].min(), &p(0, 0));
    assert_eq!(touching.remainder[0].max(), &p(10, 10));
}

/// Three cuts remove 36, 4 and 20 square units from the stock. Check stage and total
/// certificates, clipped removals, every intermediate cover and the input
/// associated with each retained cut.
#[test]
fn rectangular_rest_material_graph_replays_multi_cut_area_exactly() {
    let stock = strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap();
    let cutters = vec![
        strict_new!(RectangularPocket; p(2, 2), p(8, 8)).unwrap(),
        strict_new!(RectangularPocket; p(-1, 4), p(4, 6)).unwrap(),
        strict_new!(RectangularPocket; p(8, 0), p(12, 10)).unwrap(),
    ];
    #[cfg(feature = "dispatch-trace")]
    let recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };
    let graph =
        rectangular_rest_material_graph(stock.clone(), cutters.clone(), PredicatePolicy::STRICT)
            .unwrap();

    #[cfg(feature = "dispatch-trace")]
    {
        drop(recording);
        let trace = hyperreal::dispatch_trace::take_trace();
        assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 118);
        assert_eq!(
            trace.operation_count("hyperlimit", "approximate_real_sign"),
            0
        );
    }
    assert_eq!(graph.stock(), &stock);
    assert_eq!(graph.cutters(), cutters);
    assert_eq!(graph.stages().len(), 3);
    assert!(graph.all_area_certified());
    assert!(graph.total_area_certification().all_satisfied());
    assert_eq!(graph.removed_area(), r(60));
    assert_eq!(graph.remaining_area(), r(40));

    assert_eq!(graph.stages()[0].cutter_index(), 0);
    assert_eq!(graph.stages()[0].before().len(), 1);
    assert_eq!(graph.stages()[0].cuts().len(), 1);
    assert_eq!(graph.stages()[0].cuts()[0].subject_index, 0);
    assert_eq!(
        graph.stages()[0].cuts()[0].removed.as_ref().unwrap().min(),
        &p(2, 2)
    );
    assert_eq!(
        graph.stages()[0].cuts()[0].removed.as_ref().unwrap().max(),
        &p(8, 8)
    );
    assert_eq!(graph.stages()[0].after().len(), 4);

    assert_eq!(graph.stages()[1].before().len(), 4);
    assert_eq!(
        graph.stages()[1]
            .cuts()
            .iter()
            .filter(|cut| cut.removed.is_some())
            .count(),
        1
    );
    assert_eq!(graph.stages()[2].after(), graph.remaining());
    let rectangle = |x0, y0, x1, y1| strict_new!(RectangularPocket; p(x0,y0),p(x1,y1)).unwrap();
    let removed = [
        (0, rectangle(2, 2, 8, 8)),
        (0, rectangle(0, 4, 2, 6)),
        (2, rectangle(8, 0, 10, 10)),
    ];
    let left = rectangle(0, 0, 2, 10);
    let right = rectangle(8, 0, 10, 10);
    let bottom = rectangle(2, 0, 8, 2);
    let top = rectangle(2, 8, 8, 10);
    let lower_left = rectangle(0, 0, 2, 4);
    let upper_left = rectangle(0, 6, 2, 10);
    let covers = [
        vec![stock],
        vec![left, right.clone(), bottom.clone(), top.clone()],
        vec![
            lower_left.clone(),
            upper_left.clone(),
            right,
            bottom.clone(),
            top.clone(),
        ],
        vec![lower_left, upper_left, bottom, top],
    ];
    for (index, stage) in graph.stages().iter().enumerate() {
        assert_eq!(stage.cutter_index(), index);
        assert_eq!(stage.cutter(), &cutters[index]);
        assert_eq!(stage.before(), covers[index]);
        assert_eq!(stage.after(), covers[index + 1]);
        let (source, clip) = &removed[index];
        assert!(stage.area_certification().all_satisfied());
        assert_eq!(stage.cuts().len(), stage.before().len());
        for (expected, cut) in stage.cuts().iter().enumerate() {
            assert_eq!(cut.subject_index, expected);
            assert_eq!(cut.difference.subject, covers[index][expected]);
            assert_eq!(cut.difference.cutter, cutters[index]);
            assert_eq!(cut.removed.as_ref(), (expected == *source).then_some(clip));
            for piece in &cut.difference.remainder {
                assert_ne!(piece.min().x, piece.max().x);
                assert_ne!(piece.min().y, piece.max().y);
            }
        }
    }
}

/// Reject an empty cutter list. Disjoint and touching cuts preserve all material. After
/// full removal the next stage certifies an empty input.
#[test]
fn rectangular_rest_material_graph_handles_disjoint_touching_and_full_cover() {
    assert_eq!(
        rectangular_rest_material_graph(
            strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
            Vec::<RectangularPocket>::new(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RectangularRestMaterialError::EmptyCutterSet
    );

    let disjoint_and_touching = rectangular_rest_material_graph(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        vec![
            strict_new!(RectangularPocket; p(11, 0), p(12, 10)).unwrap(),
            strict_new!(RectangularPocket; p(10, 0), p(11, 10)).unwrap(),
        ],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(disjoint_and_touching.all_area_certified());
    assert_eq!(disjoint_and_touching.removed_area(), r(0));
    assert_eq!(disjoint_and_touching.remaining_area(), r(100));
    assert_eq!(disjoint_and_touching.remaining().len(), 1);
    assert_eq!(
        disjoint_and_touching.stages()[0].cuts()[0]
            .difference
            .relation,
        RectangularRegionRelation::Disjoint
    );
    assert_eq!(
        disjoint_and_touching.stages()[1].cuts()[0]
            .difference
            .relation,
        RectangularRegionRelation::Touching
    );

    let covered = rectangular_rest_material_graph(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        vec![
            strict_new!(RectangularPocket; p(-1, -1), p(11, 11)).unwrap(),
            strict_new!(RectangularPocket; p(2, 2), p(4, 4)).unwrap(),
        ],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(covered.all_area_certified());
    assert_eq!(covered.removed_area(), r(100));
    assert_eq!(covered.remaining_area(), r(0));
    assert!(covered.remaining().is_empty());
    assert!(covered.stages()[1].before().is_empty());
    assert!(covered.stages()[1].cuts().is_empty());
    assert!(covered.stages()[1].area_certification().all_satisfied());
}
