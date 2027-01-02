//! Reconstruct line runs from retained chords and materialized Béziers.
//!
//! A geometric decline can preserve an input boundary. A refused proof,
//! exhausted ID range or interrupted operation must withhold the result.
//! Check directed edges and source ownership before reusing a merged loop.

use super::certified_successor_tests::square_region;
use super::*;
use crate::Point2;
use crate::test_support::{after_denial, decided_ok};

/// Represent a horizontal traversal as either a retained chord or an affine quadratic.
fn piece(a: impl Into<Real>, b: impl Into<Real>, retained: bool) -> BezierSplitFragment2 {
    let start = Point2::from_values(a, 0);
    let end = Point2::from_values(b, 0);
    if retained {
        BezierSplitFragment2::AlgebraicChord(decided_ok(crate::BezierAlgebraicChord2::try_new(
            start.into(),
            end.into(),
            &CurveContext::STRICT,
        )))
    } else {
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(crate::LineSeg2::try_new(start, end).unwrap())
                    .unwrap(),
            ),
        }
    }
}

/// A denied attempt must report a Boolean blocker even for optional compaction.
#[track_caller]
fn expect_refusal<T>(query: impl FnOnce() -> ExactCurveResult<T>) {
    after_denial(|| {
        assert!(
            matches!(query(),Err(ExactCurveError::Blocked(blocker)) if blocker.operation()==CurveOperation2::Boolean && blocker.reason()==UncertaintyReason::BudgetExhausted)
        )
    });
}

/// The join is at x=1. Retry must emit the complete line from 0 to 3.
fn check_join(retained: bool) {
    let region = square_region(0, 0, 3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let first = piece(0, 1, retained);
        let second = piece(1, 3, retained);
        let query = || context.merge_certified_boolean_line_fragments(&first, &second);
        expect_refusal(query);
        if !retained {
            crate::test_support::assert_storage_blocker(
                crate::bezier::refuse_line_image(0, query),
                CurveOperation2::Boolean,
            );
        }
        let merged = query().unwrap().unwrap();
        let line = decided_ok(crate::bezier_region::retained_line_fragment_segment(
            &merged, &policy,
        ));
        assert_eq!(line.start(), &pt!(0, 0));
        assert_eq!(line.end(), &pt!(3, 0));
        assert!(
            context
                .merge_certified_boolean_line_fragments(&first, &piece(1, 0, retained))
                .unwrap()
                .is_none()
        );
    }
}

/// A denied cross sign cannot certify a decision to keep separate chords.
#[test]
fn retained_join() {
    check_join(true);
}

/// Materialized line recognition must obey the same budget as retained joins.
#[test]
fn materialized_join() {
    check_join(false);
}

/// A square has no forward collinear neighbors. A refused pass cannot
/// publish the original square as if it had checked every junction.
#[test]
fn coalescing() {
    let region = square_region(0, 0, 3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let query = || context.coalesce_certified_boolean_line_runs(region.clone());
        expect_refusal(query);
        let replay = query().unwrap();
        assert_eq!(replay.len(), 1);
        assert_eq!(replay.boundary_loops()[0].len(), 4);
    }
}

/// A resource blocker cannot authorize the optional line-image fallback.
/// The next pass still owns all four edges.
#[test]
fn image_compaction() {
    let region = square_region(0, 0, 3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let query = || context.compact_line_image_result_or_retain(region.clone());
        expect_refusal(query);
        let replay = query().unwrap();
        assert_eq!(replay.len(), 1);
        assert_eq!(replay.boundary_loops()[0].len(), 4);
    }
}

/// Only an ordinary geometric decline can defer a line decision.
/// Preserve both resource reasons even outside a work scope.
#[test]
fn optional_line_evidence() {
    let decide = CurveRegionBooleanContext::optional_line_predicate::<bool>;
    assert_eq!(decide(Classification::Decided(false)).unwrap(), Some(false));
    assert_eq!(
        decide(Classification::Uncertain(UncertaintyReason::Unsupported)).unwrap(),
        None
    );
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        assert!(
            matches!(decide(Classification::Uncertain(reason)),Err(ExactCurveError::Blocked(blocker)) if blocker.reason()==reason && blocker.operation()==CurveOperation2::Boolean)
        );
    }
    expect_refusal(|| decide(Classification::Decided(true)));
}

/// The affine controls are (0,0), (1,0) and (2,0). Starting with
/// homogeneous data leaves projection of that net to the first fit.
fn cold_horizontal() -> BezierSubcurve2 {
    use crate::HomogeneousControl2;
    BezierSubcurve2::Rational(
        RationalBezier2::from_homogeneous_controls(vec![
            HomogeneousControl2::new(r!(0), r!(0), r!(1)),
            HomogeneousControl2::new(r!(2), r!(0), r!(2)),
            HomogeneousControl2::new(r!(2), r!(0), r!(1)),
        ])
        .unwrap(),
    )
}

/// Replace the bottom edge by its exact rational chart after preparation.
/// A refused fit cannot leave a cached negative for the next reconstruction.
#[test]
fn cold_line_fit_retries_in_the_same_arrangement() {
    let region = square_region(0, 0, 2, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for mut context in [
            CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap(),
            CurveRegionBooleanContext::try_new(&region, &region, &policy).unwrap(),
        ] {
            let geometry = CurveSupport2::Bezier(cold_horizontal());
            let bottom = &mut context.data.carriers[0];
            bottom.family = geometry.family();
            bottom.geometry = geometry;
            let fit = || context.strict_line_image_only();
            let refused = crate::storage::with_refused_workspace(3, 0, fit);
            assert_eq!(context.data.strict_line_image_only.get(), None);
            assert_eq!(
                refused,
                Err(context.blocked(0, UncertaintyReason::StorageUnavailable))
            );
            assert_eq!(fit(), Ok(true));
            assert_eq!(context.data.strict_line_image_only.get(), Some(&true));
            expect_refusal(fit);
            assert_eq!(fit(), Ok(true));
        }
    }
}

/// Two straight incident rays must still be checked for coincident
/// directions. Refusing a line proof cannot bypass that ordering step.
#[test]
fn cold_line_fit_blocks_sector_and_output_selection() {
    let region = square_region(0, 0, 2, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let mut topology = context.build_split_topology().unwrap();
        let fragment = BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: cold_horizontal(),
        };
        topology.split_fragments[0][0].fragment = fragment.clone();
        let output = [BezierArrangementFragment2::new(0, 0, fragment)];
        let sectors = || {
            regularized_incident_ray_sectors(
                &[(0, 0, true), (0, 0, true)],
                &topology,
                &[0, 1, 2, 3],
                &context,
            )
        };
        let lines = || arrangement_is_affine_line_output(&output);
        let error = ExactCurveError::blocked(
            CurveOperation2::Boolean,
            CurveFamily2::RationalBezier,
            UncertaintyReason::StorageUnavailable,
        );
        assert_eq!(
            crate::storage::with_refused_workspace(3, 0, sectors).err(),
            Some(error.clone())
        );
        let work = || topology.regularization_work(&[(0, 0), (1, 0), (2, 0), (3, 0)]);
        assert_eq!(
            crate::storage::with_refused_workspace(4, 0, work),
            Err(ExactCurveError::blocked_unattributed(
                CurveOperation2::Boolean,
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert_eq!(
            crate::storage::with_refused_workspace(3, 0, work),
            Err(error.clone())
        );
        assert_eq!(
            crate::storage::with_refused_workspace(3, 0, lines),
            Err(error)
        );
        assert_eq!(lines(), Ok(true));
        assert_eq!(
            work().unwrap(),
            [(0, 0, 0), (0, 1, 0), (0, 2, 0), (0, 3, 0)]
        );
        let links = sectors().unwrap().unwrap();
        assert!(!links.distinct);
        assert_eq!(links.winding_links, [(1, 0), (0, 0), (1, 1)]);
    }
}

/// The mixed weights give W(t) = 15 − 48t(1−t) ≥ 3 and the numerator
/// 2t W(t). The positive-weight fit cannot certify this exact segment.
/// Its decline allows general reconstruction without caching a non-fit.
#[test]
fn mixed_weight_line_fit_declines_without_a_negative_certificate() {
    let region = square_region(0, 0, 2, 2);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let curve = BezierSubcurve2::Rational(
            RationalBezier2::try_new(
                [0, -10, 12, 2].map(|x| Point2::from_values(x, 0)).to_vec(),
                [15, -1, -1, 15].map(Real::from).to_vec(),
            )
            .unwrap(),
        );
        assert_eq!(
            subcurve_is_strict_line_image(&curve),
            Err(ExactCurveError::blocked(
                CurveOperation2::Boolean,
                CurveFamily2::RationalBezier,
                UncertaintyReason::Unsupported
            ))
        );
        let geometry = CurveSupport2::Bezier(curve);
        context.data.carriers[0].family = geometry.family();
        context.data.carriers[0].geometry = geometry;
        assert_eq!(context.strict_line_image_only(), Ok(false));
        assert_eq!(context.data.strict_line_image_only.get(), None);
    }
}

/// A batch or contour table belongs to the whole operation, even when its
/// first element happens to be a quadratic.
#[track_caller]
fn expect_storage<T>(result: ExactCurveResult<T>) {
    assert_eq!(
        result.err(),
        Some(ExactCurveError::blocked_unattributed(
            CurveOperation2::Boolean,
            UncertaintyReason::StorageUnavailable,
        ))
    );
}

/// Refusing the last allocation must withhold all four outputs, including
/// on the two fast paths. Check the operation order on retry.
#[test]
fn batch_publication() {
    let first = square_region(0, 0, 4, 4);
    for (second, areas) in [
        (CurveRegion2::empty(), [16, 0, 16, 16]),
        (first.clone(), [16, 16, 0, 0]),
        (square_region(2, 0, 6, 4), [24, 8, 8, 16]),
    ] {
        let query = || first.boolean_regions(&second);
        expect_storage(storage::refuse_box_for::<[CurveRegion2; 4], _>(query));
        let batch = query().unwrap();
        // The two middle results can have equal area. Only the difference
        // can contain the left strip without the right strip in that case.
        if areas == [24, 8, 8, 16] {
            use RegionPointLocation::{Inside, Outside};
            for (x, expected) in [
                (1, [Inside, Outside, Inside, Inside]),
                (3, [Inside, Inside, Outside, Outside]),
                (5, [Inside, Outside, Outside, Inside]),
            ] {
                let point = Point2::from_values(x, 2).into();
                assert_eq!(
                    [
                        batch.union(),
                        batch.intersection(),
                        batch.difference(),
                        batch.xor()
                    ]
                    .map(|region| region.classify_point(&point).unwrap()),
                    expected
                );
            }
        }
        for (region, area) in [
            batch.union(),
            batch.intersection(),
            batch.difference(),
            batch.xor(),
        ]
        .into_iter()
        .zip(areas)
        {
            assert_eq!(region.is_empty(), area == 0);
            assert_eq!(region.filled_area().unwrap(), Some(Real::from(area)));
        }
    }
}

/// Recover a frame whose inner square is a hole. Refusing either contour
/// list, the segment row or the lazy role table cannot return the input.
#[test]
fn mixed_contour_storage() {
    let outer = square_region(0, 0, 8, 8);
    let inner = square_region(2, 2, 6, 6);
    let frame = outer.boolean_region(&inner, BooleanOp::Difference).unwrap();
    let context = CurveRegionBooleanContext::try_new_unary(&frame, &CurveContext::STRICT).unwrap();
    let query = || context.compact_line_image_result_or_retain(frame.clone());
    expect_storage(storage::refuse_workspace_for::<Segment2, _>(4, query));
    for skip in 0..2 {
        expect_storage(storage::interrupt_growth::<crate::Contour2, _>(
            skip, None, query,
        ));
    }
    expect_storage(storage::refuse_workspace_for::<CurveRegionLoopRole, _>(
        2, query,
    ));
    let result = query().unwrap();
    assert_eq!(
        result.loop_roles().unwrap(),
        [CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole]
    );
    assert_eq!(result.filled_area().unwrap(), Some(Real::from(48)));
    assert!(
        result
            .boolean_region(&inner, BooleanOp::Intersection)
            .unwrap()
            .is_empty()
    );
}

/// The lobes of a bow tie cancel in the area integral, but their edges
/// have no reverse mates. Compaction cannot discard either lobe.
#[test]
fn zero_area_requires_reverse_incidence() {
    let points = [pt!(0, 0), pt!(2, 2), pt!(0, 2), pt!(2, 0), pt!(0, 0)];
    let contour = crate::Contour2::try_new(
        points
            .windows(2)
            .map(|pair| {
                Segment2::Line(LineSeg2::try_new(pair[0].clone(), pair[1].clone()).unwrap())
            })
            .collect(),
    )
    .unwrap();
    assert_eq!(
        contour
            .signed_area_with_policy(&CurveContext::STRICT)
            .unwrap(),
        Some(Real::zero())
    );
    assert!(!affine_contour_is_exact_zero_chain(&contour).unwrap());
}

/// Opposite traversals have zero winding but still require a pairing proof.
fn retrace() -> CurveRegion2 {
    CurveRegion2::new(vec![
        crate::CurveRegionBoundaryLoop2::new(
            vec![piece(0, 1, false), piece(1, 0, false)],
            &CurveContext::STRICT,
        )
        .unwrap(),
    ])
    .unwrap()
}

/// After the input, adjacency and merged segment tables, refuse the two
/// pairing flags. Exhaustion cannot stand in for a missing reverse mate.
#[test]
fn cancellation_storage() {
    let square = square_region(0, 0, 4, 4);
    let context = CurveRegionBooleanContext::try_new_unary(&square, &CurveContext::STRICT).unwrap();
    let chain = retrace();
    let query = || context.compact_line_image_result_or_retain(chain.clone());
    expect_storage(storage::with_refused_workspace(2, 3, query));
    let token = crate::CancellationToken::new();
    let attempt = crate::evaluate_with_cancellable_budget(
        crate::PredicatePolicy::STRICT,
        crate::WorkBudget::UNLIMITED,
        &token,
        || {
            assert_eq!(
                storage::interrupt_workspace(2, 3, Some(token.clone()), query).unwrap_err(),
                ExactCurveError::blocked_unattributed(
                    CurveOperation2::Boolean,
                    UncertaintyReason::BudgetExhausted
                )
            );
        },
    );
    assert_eq!(
        attempt.result.unwrap_err().kind(),
        crate::WorkKind::Cancellation
    );
    assert!(query().unwrap().is_empty());
}

/// Simulate qualification after the input was certified, before the final
/// role proof. Reusing either output must still consume permission.
#[test]
fn late_compaction_qualification() {
    let square = square_region(0, 0, 4, 4);
    let policy = CurveContext::APPROXIMATE_512;
    let context = CurveRegionBooleanContext::try_new_unary(&square, &policy).unwrap();
    for (input, empty) in [(square.clone(), false), (retrace(), true)] {
        let result = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, || {
            policy.observe_approximate_512();
            context.compact_line_image_result_or_retain(input)
        });
        assert_eq!(
            result.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        let output = result.into_unverified().unwrap();
        assert_eq!(output.is_empty(), empty);
        assert!(
            matches!(output.regularized_region(), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::Predicate)
        );
        let replay = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, || {
            output.regularized_region()
        });
        assert_eq!(
            replay.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        assert_eq!(replay.into_unverified().unwrap().is_empty(), empty);
    }
    assert!(square.regularized_region().is_ok());
    assert!(
        CurveRegion2::empty()
            .regularized_region()
            .unwrap()
            .is_empty()
    );
}

/// Traverse 0 → 1 → z → far → 0 where z is a mathematical zero
/// beyond the strict comparison frontier. Rotation changes which end
/// of the first edge needs the equality proof.
fn symbolic_retrace(far: i32, rotation: usize) -> CurveRegion2 {
    let zero = crate::test_support::terminally_unresolved_zero();
    assert_eq!(
        compare_reals(&Real::zero(), &zero, &CurveContext::STRICT),
        None
    );
    let mut fragments = vec![
        piece(0, 1, false),
        piece(1, zero.clone(), false),
        piece(zero, far, false),
        piece(far, 0, false),
    ];
    fragments.rotate_left(rotation);
    CurveRegion2::new(vec![
        crate::CurveRegionBoundaryLoop2::new(fragments, &CurveContext::STRICT).unwrap(),
    ])
    .unwrap()
}

/// Failure to certify a reverse mate cannot prove invalid topology or
/// authorize returning an unverified zero-area loop as a filled region.
#[test]
fn unresolved_reverse_mate_blocks_compaction() {
    let square = square_region(0, 0, 4, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&square, &policy).unwrap();
        for rotation in 0..4 {
            let chain = symbolic_retrace(2, rotation);
            let result = context.compact_line_image_result_or_retain(chain);
            assert_eq!(
                result.err(),
                Some(ExactCurveError::blocked(
                    CurveOperation2::Boolean,
                    CurveFamily2::Line,
                    UncertaintyReason::RealSign
                ))
            );
        }
    }
}

/// With far = 1 the last edge exactly reverses the first, and the inner
/// two reverse each other. An earlier uncertain pairing must not win.
#[test]
fn later_proved_reverse_mate_cancels() {
    let square = square_region(0, 0, 4, 4);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&square, &policy).unwrap();
        for rotation in 0..4 {
            let chain = symbolic_retrace(1, rotation);
            let empty = context.compact_line_image_result_or_retain(chain).unwrap();
            assert!(empty.is_empty());
            assert!(empty.regularized_region().unwrap().is_empty());
        }
    }
}

/// A curved lens cannot be represented by line segments. Declining the
/// optional conversion must preserve both original quadratic spans.
#[test]
fn unavailable_line_image_keeps_the_curved_boundary() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let path = crate::region_pipeline_tests::quadratic_lens_path(0, 4, 2);
        let lens = CurveRegion2::try_from_boundary_paths_raw(&[path], &policy).unwrap();
        let context = CurveRegionBooleanContext::try_new_unary(&lens, &policy).unwrap();
        let retained = context
            .compact_line_image_result_or_retain(lens.clone())
            .unwrap();
        assert!(std::ptr::eq(
            lens.boundary_loops(),
            retained.boundary_loops()
        ));
        assert_eq!(retained.boundary_loops()[0].len(), 2);
    }
}

/// Optional support recognition can decline geometrically. A refused
/// support or fresh line-image owner must interrupt either consumer.
#[test]
fn retained_line_carrier_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let square = square_region(0, 0, 3, 3);
        let context = || CurveRegionBooleanContext::try_new_retained_loop(&square, 0, &policy);
        crate::test_support::assert_storage_blocker(
            crate::storage::refuse_workspace_for::<RegionCarrier, _>(4, context),
            CurveOperation2::Classification,
        );
        assert_eq!(context().unwrap().data.carriers.len(), 4);
        for operation in [CurveOperation2::Boolean, CurveOperation2::Classification] {
            let BezierSplitFragment2::Materialized { curve, .. } = piece(0, 8, false) else {
                unreachable!()
            };
            let fragment = BezierSplitFragment2::RetainedBezier {
                reversed: true,
                start: BezierParameter2::Exact(r!(1 / 4)),
                end: BezierParameter2::Exact(r!(3 / 4)),
                source_curve: curve,
                start_image: None,
                end_image: None,
            };
            let build = || {
                build_region_carrier(
                    operation,
                    &fragment,
                    CurveRegionBooleanOperand2::First,
                    0,
                    0,
                    true,
                    &policy,
                )
            };
            for result in [
                crate::storage::interrupt_owner::<crate::segment::LineSupport2, _>(0, None, build),
                crate::bezier::refuse_line_image(0, build),
            ] {
                crate::test_support::assert_storage_blocker(result, operation);
            }
            let carrier = build().unwrap();
            assert!(!carrier.reversed);
            let CurveSupport2::Bezier(BezierSubcurve2::Quadratic(q)) = carrier.geometry else {
                panic!("missing affine span")
            };
            assert_eq!(q.start(), &pt!(6, 0));
            assert_eq!(q.control(), &pt!(4, 0));
            assert_eq!(q.end(), &pt!(2, 0));
            assert_eq!(
                q.retained_exact_line_image()
                    .unwrap()
                    .directed_support_delta(),
                (r!(-8), Real::zero())
            );
        }
    }
}

/// Conversion to an axis chart must carry the exact parallel contact,
/// including its parameter and orientation, through the Boolean carrier.
#[test]
fn axis_chord_retains_parallel_contact() {
    use crate::bezier::BezierParallelLineTangentContact2 as Contact;
    use crate::{BezierEndpoint, LineSeg2};
    let p = Point2::from_values;
    let source = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1));
    let parallel = source.parallel_left(Real::zero()).unwrap();
    let contact = Contact::new(parallel, Real::zero(), BezierEndpoint::Start, false);
    let q = QuadraticBezier2::from_line_and_contacts(
        LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap(),
        [contact.clone()],
    )
    .unwrap();
    let fragment = BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(q),
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for operation in [CurveOperation2::Boolean, CurveOperation2::Classification] {
            let build = || {
                build_region_carrier(
                    operation,
                    &fragment,
                    CurveRegionBooleanOperand2::First,
                    0,
                    0,
                    true,
                    &policy,
                )
            };
            crate::test_support::assert_storage_blocker(
                crate::bezier_offset::refuse_chord(0, build),
                operation,
            );
            let carrier = build().unwrap();
            let CurveSupport2::Line(chord) = carrier.geometry else {
                panic!("missing axis chord")
            };
            let BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::Quadratic(curve),
                ..
            } = &fragment
            else {
                unreachable!()
            };
            assert!(std::ptr::eq(
                curve.retained_parallel_line_tangent_contacts(),
                chord.parallel_tangent_contacts()
            ));
            assert_eq!(
                chord.parallel_tangent_contacts(),
                std::slice::from_ref(&contact)
            );
        }
    }
}

/// Split the bottom edge of `[0, 3]²` across the end of the stored cycle.
/// The first four source IDs are 0 through 3. The last ID can be sparse.
fn split_square(last: usize, retained: bool) -> CurveRegion2 {
    let square = square_region(0, 0, 3, 3);
    let mut edges = square.boundary_loops()[0].fragments().to_vec();
    edges[0] = piece(1, 3, retained);
    edges.push(piece(0, 1, retained));
    let sources = [0, 1, 2, 3, last]
        .into_iter()
        .map(|i| crate::CurveRegionFragmentSource2::new(i, i, 0))
        .collect();
    let boundary = crate::CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
        edges,
        Some(sources),
        &CurveContext::STRICT,
    )
    .unwrap();
    CurveRegion2::new(vec![boundary]).unwrap()
}

/// A successful wraparound merge restores the four directed sides and
/// gives the new fragments distinct IDs beyond all the input IDs.
fn check_coalesced_square(region: &CurveRegion2, last: usize, policy: &CurveContext) {
    assert!(region.has_regularized_filled_left_topology(policy));
    let [boundary] = region.boundary_loops() else {
        panic!("expected one square")
    };
    assert_eq!(boundary.len(), 4);
    let points = [pt!(0, 0), pt!(3, 0), pt!(3, 3), pt!(0, 3)];
    for (i, fragment) in boundary.fragments().iter().enumerate() {
        let line = decided_ok(crate::bezier_region::retained_line_fragment_segment(
            fragment, policy,
        ));
        assert_eq!(line.start(), &points[i]);
        assert_eq!(line.end(), &points[(i + 1) % 4]);
        assert_eq!(
            boundary.arrangement_sources().unwrap()[i].arrangement_fragment_index(),
            last + (i + 1)
        );
    }
}

/// A refused loop, fragment or provenance row must withhold the entire
/// region. Retry the same input and consume the completed square again.
#[test]
fn coalescing_wraparound_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for retained in [false, true] {
            let region = split_square(9, retained);
            let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
            let query = || context.coalesce_certified_boolean_line_runs(region.clone());
            expect_storage(storage::refuse_workspace_for::<
                crate::CurveRegionBoundaryLoop2,
                _,
            >(1, query));
            expect_storage(storage::refuse_workspace_for::<BezierSplitFragment2, _>(
                5, query,
            ));
            expect_storage(storage::refuse_workspace_for::<
                crate::CurveRegionFragmentSource2,
                _,
            >(4, query));
            // Loop validation and the final check across loops each sort an ID copy.
            for skip in 0..2 {
                expect_storage(storage::interrupt_workspace_for::<usize, _>(
                    4, skip, None, query,
                ));
            }
            let token = crate::CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let interrupted = storage::interrupt_workspace_for::<usize, _>(
                        4,
                        1,
                        Some(token.clone()),
                        query,
                    );
                    assert_eq!(
                        interrupted.unwrap_err(),
                        ExactCurveError::blocked_unattributed(
                            CurveOperation2::Boolean,
                            UncertaintyReason::BudgetExhausted
                        )
                    );
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            let output = query().unwrap();
            check_coalesced_square(&output, 9, &policy);
            let again = context
                .coalesce_certified_boolean_line_runs(output.clone())
                .unwrap();
            check_coalesced_square(&again, 9, &policy);
            assert!(
                output
                    .boolean_region(&square_region(0, 0, 3, 3), BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
        }
    }
}

/// An untouched second component owns the largest ID. The merged first
/// component must skip all its IDs, and validation must cover both loops.
#[test]
fn coalescing_disjoint_source_ownership() {
    let split = split_square(9, true);
    let other = square_region(5, 0, 8, 3);
    let sources =
        [12, 10, 11, 13].map(|index| crate::CurveRegionFragmentSource2::new(index, index, 0));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        // Materialize the retained chords first. Conversion itself changes
        // a loop and would legitimately replace its arrangement records.
        let prepared = CurveRegionBooleanContext::try_new_unary(&other, &policy)
            .unwrap()
            .coalesce_certified_boolean_line_runs(other.clone())
            .unwrap();
        let other_loop = crate::CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
            prepared.boundary_loops()[0].fragments().to_vec(),
            Some(sources.to_vec()),
            &policy,
        )
        .unwrap();
        let region =
            CurveRegion2::new(vec![split.boundary_loops()[0].clone(), other_loop]).unwrap();
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let query = || context.coalesce_certified_boolean_line_runs(region.clone());
        expect_storage(storage::refuse_workspace_for::<usize, _>(8, query));
        let output = query().unwrap();
        let [changed, unchanged] = output.boundary_loops() else {
            panic!("two disjoint squares")
        };
        assert_eq!(unchanged.arrangement_sources(), Some(sources.as_slice()));
        assert_eq!(
            changed
                .arrangement_sources()
                .unwrap()
                .iter()
                .map(|s| s.arrangement_fragment_index())
                .collect::<Vec<_>>(),
            [14, 15, 16, 17]
        );
        let union = square_region(0, 0, 3, 3)
            .boolean_region(&other, BooleanOp::Union)
            .unwrap();
        assert!(
            output
                .boolean_region(&union, BooleanOp::Xor)
                .unwrap()
                .is_empty()
        );
    }
}

/// Four IDs fit above MAX−4. A higher occupied ID leaves too few
/// successors, even when the source list itself has only five entries.
#[test]
fn coalescing_index_limits() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for last in [usize::MAX, usize::MAX - 3, usize::MAX - 4] {
            let region = split_square(last, false);
            let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
            let result = context.coalesce_certified_boolean_line_runs(region.clone());
            if last == usize::MAX - 4 {
                let square = result.unwrap();
                check_coalesced_square(&square, last, &policy);
                // With no merge there is no need for a further ID.
                check_coalesced_square(
                    &context
                        .coalesce_certified_boolean_line_runs(square)
                        .unwrap(),
                    last,
                    &policy,
                );
            } else {
                expect_storage(result);
            }
        }
    }
}

/// Merging the two split edges admits four exact line images. Only
/// materialized segments need the determinant filter for that junction.
#[cfg(feature = "dispatch-trace")]
#[test]
fn coalescing_wraparound_trace() {
    use hyperreal::dispatch_trace as trace;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for retained in [false, true] {
            let region = split_square(9, retained);
            let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
            for _ in 0..2 {
                trace::reset();
                let result = trace::with_recording(|| {
                    crate::evaluate_under(policy.predicate_policy(), || {
                        context.coalesce_certified_boolean_line_runs(region.clone())
                    })
                });
                let counts = trace::take_trace();
                assert_eq!(
                    counts.path_count("hypercurve", "line-endpoint-admission", "distinct-rational"),
                    12
                );
                assert_eq!(
                    counts.path_count("hyperlimit", "orient2d", "exact-word-rational-det2-filter"),
                    u64::from(!retained)
                );
                check_coalesced_square(&result.certified().unwrap().unwrap(), 9, &policy);
            }
        }
    }
}
