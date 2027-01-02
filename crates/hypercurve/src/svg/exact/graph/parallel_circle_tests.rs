use super::*;
use crate::bezier_offset::{
    BezierAlgebraicCuspSemicircle2, BezierAlgebraicCuspSemicircleFragment2,
};
use crate::test_support::decided_ok;
use crate::{CurvePoint2, Point2, QuadraticBezier2};

/// Prefix the raw definitions with their big-endian count, omitting the SVG wrapper.
fn graph_bytes(writer: GraphWriter) -> Vec<u8> {
    let mut bytes = writer.count.to_be_bytes().to_vec();
    bytes.extend_from_slice(&writer.writer.bytes);
    bytes
}

/// Replay every definition with the requested point depth and require a final circle and no tail.
fn decoded_circle(bytes: &[u8], depth: usize) -> SvgResult<BezierAlgebraicCuspSemicircle2> {
    let mut reader = ExactReader::new(bytes, 1_048_576);
    let definitions = read_definitions(&mut reader, depth, 64)?;
    assert!(reader.is_empty());
    match definitions.last() {
        Some(Definition::Circle(circle)) => Ok(circle.clone()),
        _ => panic!("the test record ends with a circle definition"),
    }
}

/// Select the left half of the unit circle using the midpoint of
/// an eastbound source at zero normal distance.
fn unit_parallel_circle() -> BezierAlgebraicCuspSemicircle2 {
    let policy = CurveContext::STRICT;
    let source = QuadraticBezier2::new(pt!(-1, 0), pt!(0, 0), pt!(1, 0));
    decided_ok(
        BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
            source.parallel_left(r!(0)).unwrap(),
            r!(1 / 2).into(),
            r!(1),
            false,
            &policy,
        ),
    )
    .unwrap()
}

/// Separate malformed references and tags from false contact claims. The valid contact
/// lies halfway around the unit semicircle and must survive a retry at depth one.
#[test]
fn replay_parallel_contact_checks_untrusted_graph_records_before_publishing() {
    let record = |bad_reference: Option<(usize, u8)>, radius: Real, location: u8, value: Real| {
        let circle = unit_parallel_circle();
        let other = QuadraticBezier2::new(pt!(-1, -1), pt!(-1, 0), pt!(-1, 1))
            .parallel_left(r!(0))
            .unwrap();
        let mut writer = GraphWriter::new(1_048_576, 256);
        let support = writer.circle(&circle).unwrap();
        let parallel = writer.parallel(&other).unwrap();
        let parameter = writer.scalar_parameter(&value.into()).unwrap();
        let mut references = [support, parallel, parameter];
        let index = writer.begin(circles::PARALLEL_NORMAL_CONTACT).unwrap();
        if let Some((slot, kind)) = bad_reference {
            references[slot] = match kind {
                0 => u32::MAX,
                1 => index,
                2 => references[(slot + 1) % references.len()],
                _ => unreachable!(),
            };
        }
        for reference in references {
            writer.writer.write_u32(reference).unwrap();
        }
        writer.writer.write_real(&radius).unwrap();
        writer.writer.write_u8(location).unwrap();
        graph_bytes(writer)
    };
    let decode = |bytes: &[u8], depth| {
        let mut reader = ExactReader::new(bytes, 1_048_576);
        read_definitions(&mut reader, depth, 64)
    };
    for slot in 0..3 {
        for kind in 0..3 {
            assert!(matches!(
                decode(&record(Some((slot, kind)), r!(1), 1, r!(1 / 2)), 256),
                Err(SvgError::MalformedInput(_))
            ));
        }
    }
    for location in [3, u8::MAX] {
        assert!(matches!(
            decode(&record(None, r!(1), location, r!(1 / 2)), 256),
            Err(SvgError::MalformedInput(_))
        ));
    }
    for (radius, location, value) in [
        (r!(1), 0, r!(1 / 2)),
        (r!(1), 2, r!(1 / 2)),
        (r!(0), 1, r!(1 / 2)),
        (r!(-1), 1, r!(1 / 2)),
        (r!(2), 1, r!(1 / 2)),
        (r!(1), 1, r!(1 / 4)),
    ] {
        assert!(matches!(
            decode(&record(None, radius, location, value), 256),
            Err(SvgError::Exact(ExactCurveError::Invalid {
                cause: crate::CurveError::InvalidCurveParameter,
                ..
            }))
        ));
    }
    let valid = record(None, r!(1), 1, r!(1 / 2));
    assert!(matches!(
        decode(&valid, 0),
        Err(SvgError::SizeOverflow { .. })
    ));
    for removed in [1, 2] {
        assert!(decode(&valid[..valid.len() - removed], 256).is_err());
    }
    let definitions = decode(&valid, 1).unwrap();
    let Some(Definition::CircleParameter { parameter, .. }) = definitions.last() else {
        panic!("a checked angular contact is published only after complete replay");
    };
    assert_eq!(
        decided_ok(parameter.order_to_real(&r!(1 / 2), &CurveContext::STRICT)),
        std::cmp::Ordering::Equal
    );
}

/// At the positive root of 2t² − 1, the selected center is (√2, 3). Check both signed
/// radii and orientations. Reversal swaps traversal endpoints while evaluation keeps
/// the support parameter. Verify graph bytes separately from the three exact points.
#[test]
fn replay_parallel_normal_frame_preserves_selected_center_and_oriented_image() {
    let parameter = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![r!(-1), r!(0), r!(2)]).unwrap(),
            BezierParameterInterval::try_new(r!(1 / 2), r!(1)).unwrap(),
        )
        .unwrap(),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for radius in [r!(2), r!(-2)] {
            for clockwise in [false, true] {
                let source = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0));
                let support = source.parallel_left(r!(3)).unwrap();
                let circle = decided_ok(
                    BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                        support,
                        parameter.clone().into(),
                        radius.clone(),
                        clockwise,
                        &policy,
                    ),
                )
                .unwrap();
                let mut writer = GraphWriter::new(1_048_576, 256);
                writer.circle(&circle).unwrap();
                let bytes = graph_bytes(writer);
                let restored = decoded_circle(&bytes, 256).unwrap();
                assert!(restored.uses_selected_parallel_normal_frame());
                let definition = restored.native_parallel_normal_definition().unwrap();
                assert_eq!(
                    definition
                        .center_parameter
                        .same_value(&parameter.clone().into(), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                );
                // The source has unit tangent (1,0). Its selected center is
                // (sqrt(2),3), independent of the replay implementation.
                let x = r!(2).sqrt().unwrap();
                let expected: [CurvePoint2; 3] = [
                    Point2::new(x.clone(), r!(3) + &radius).into(),
                    Point2::new(
                        &x + if clockwise {
                            radius.clone()
                        } else {
                            -radius.clone()
                        },
                        r!(3),
                    )
                    .into(),
                    Point2::new(x, r!(3) - &radius).into(),
                ];
                for (value, point) in [r!(0), r!(1 / 2), r!(1)].into_iter().zip(&expected) {
                    let actual = decided_ok(restored.point_evidence_at(&value, &policy));
                    assert_eq!(
                        actual.same_point(point, &policy),
                        Classification::Decided(true)
                    );
                }
                let mut writer = GraphWriter::new(1_048_576, 256);
                writer.circle(&restored).unwrap();
                assert_eq!(graph_bytes(writer), bytes);

                for reversed in [false, true] {
                    let curve = Curve2::try_from(
                        BezierAlgebraicCuspSemicircleFragment2::full(restored.clone(), &policy)
                            .unwrap(),
                    )
                    .unwrap();
                    let curve = if reversed {
                        curve.reversed().unwrap()
                    } else {
                        curve
                    };
                    let mut writer = GraphWriter::new(1_048_576, 256);
                    let reference = writer.curve(&curve).unwrap();
                    let bytes = graph_bytes(writer);
                    let mut reader = ExactReader::new(&bytes, 1_048_576);
                    let definitions = read_definitions(&mut reader, 256, 64).unwrap();
                    let replayed = curve_reference(&definitions, reference as usize).unwrap();
                    let Some(crate::BezierSplitFragment2::AlgebraicCuspSemicircle(fragment)) =
                        replayed.retained_fragment()
                    else {
                        panic!("the source-normal circle remains a selected circle");
                    };
                    assert_eq!(fragment.is_reversed(), reversed);
                    assert_eq!(
                        replayed.reversal_parameter_affine_map().unwrap(),
                        (r!(1), r!(0))
                    );
                    assert_eq!(
                        replayed
                            .start()
                            .same_point(&expected[if reversed { 2 } else { 0 }], &policy),
                        Classification::Decided(true)
                    );
                    assert_eq!(
                        replayed
                            .end()
                            .same_point(&expected[if reversed { 0 } else { 2 }], &policy),
                        Classification::Decided(true)
                    );
                    for (index, value) in [r!(0), r!(1 / 2), r!(1)].into_iter().enumerate() {
                        let actual = replayed.point_at(&value.into()).unwrap();
                        assert_eq!(
                            actual.same_point(&expected[index], &policy),
                            Classification::Decided(true)
                        );
                    }
                    let mut writer = GraphWriter::new(1_048_576, 256);
                    writer.curve(replayed).unwrap();
                    assert_eq!(graph_bytes(writer), bytes);
                }
            }
        }
    }
}

/// Bypass the constructor to test strict replay. Zero radius is invalid, stationary
/// source and pole block the normal, and bad graph references are malformed.
#[test]
fn replay_parallel_normal_frame_rechecks_radius_stationary_source_and_references() {
    let source = QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(1, 0));
    let support = source.parallel_left(r!(3)).unwrap();
    for (parameter, radius, zero_radius) in [(r!(1 / 2), r!(0), true), (r!(0), r!(2), false)] {
        // Author deliberately untrusted records without using the constructor.
        let mut writer = GraphWriter::new(1_048_576, 256);
        let support = writer.parallel(&support).unwrap();
        let parameter = writer.scalar_parameter(&parameter.into()).unwrap();
        writer.begin(circles::PARALLEL_NORMAL_CIRCLE).unwrap();
        writer.writer.write_u32(support).unwrap();
        writer.writer.write_u32(parameter).unwrap();
        writer.writer.write_real(&radius).unwrap();
        writer.writer.write_bool(false).unwrap();
        let Err(SvgError::Exact(error)) = decoded_circle(&graph_bytes(writer), 256) else {
            panic!("the untrusted frame must retain its typed exact failure");
        };
        if zero_radius {
            assert!(matches!(
                error,
                ExactCurveError::Invalid {
                    cause: crate::CurveError::InvalidCurveParameter,
                    ..
                }
            ));
        } else {
            let ExactCurveError::Blocked(blocker) = error else {
                panic!("an undefined normal retains the source owner's blocker");
            };
            assert_eq!(blocker.reason(), crate::UncertaintyReason::Boundary);
        }
    }
    let pole = crate::RationalBezier2::from_homogeneous_controls(vec![
        crate::HomogeneousControl2::new(r!(0), r!(0), r!(1)),
        crate::HomogeneousControl2::new(r!(-1), r!(0), r!(-1)),
    ])
    .unwrap()
    .parallel_left(r!(3))
    .unwrap();
    let mut writer = GraphWriter::new(1_048_576, 256);
    let pole = writer.parallel(&pole).unwrap();
    let parameter = writer.scalar_parameter(&r!(1 / 2).into()).unwrap();
    writer.begin(circles::PARALLEL_NORMAL_CIRCLE).unwrap();
    writer.writer.write_u32(pole).unwrap();
    writer.writer.write_u32(parameter).unwrap();
    writer.writer.write_real(&r!(2)).unwrap();
    writer.writer.write_bool(false).unwrap();
    let Err(SvgError::Exact(ExactCurveError::Blocked(blocker))) =
        decoded_circle(&graph_bytes(writer), 256)
    else {
        panic!("a pole must retain the source owner's blocker");
    };
    assert_eq!(blocker.reason(), crate::UncertaintyReason::Boundary);
    for references in [[0, 2], [3, 2], [99, 2], [1, 1], [1, 3], [1, 99]] {
        let mut writer = GraphWriter::new(1_048_576, 256);
        assert_eq!(writer.parallel(&support).unwrap(), 1);
        assert_eq!(
            writer
                .parameter(&BezierParameter2::Exact(r!(1 / 2)))
                .unwrap(),
            2
        );
        assert_eq!(writer.begin(circles::PARALLEL_NORMAL_CIRCLE).unwrap(), 3);
        for reference in references {
            writer.writer.write_u32(reference).unwrap();
        }
        writer.writer.write_real(&r!(2)).unwrap();
        writer.writer.write_bool(false).unwrap();
        assert!(matches!(
            decoded_circle(&graph_bytes(writer), 256),
            Err(SvgError::MalformedInput(_))
        ));
    }
}

/// Retry with fresh readers and writers after depth or byte refusal. A frame built
/// after consuming a terminal decision must remain ineligible for exact export.
#[test]
fn parallel_normal_frame_depth_failure_does_not_poison_retry_or_policy() {
    let build = |policy: &CurveContext| {
        let source = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0));
        decided_ok(
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                source.parallel_left(r!(3)).unwrap(),
                r!(1 / 2).into(),
                r!(2),
                false,
                policy,
            ),
        )
        .unwrap()
    };
    let circle = build(&CurveContext::STRICT);
    let mut writer = GraphWriter::new(1_048_576, 256);
    writer.circle(&circle).unwrap();
    let bytes = graph_bytes(writer);
    assert!(matches!(
        decoded_circle(&bytes, 0),
        Err(SvgError::SizeOverflow { .. })
    ));
    assert!(decoded_circle(&bytes, 1).is_ok());
    let mut writer = GraphWriter::new(1_048_576, 0);
    assert!(matches!(
        writer.circle(&circle),
        Err(SvgError::SizeOverflow { .. })
    ));
    let mut writer = GraphWriter::new(1_048_576, 1);
    writer.circle(&circle).unwrap();
    assert_eq!(graph_bytes(writer), bytes);
    let mut writer = GraphWriter::new(16, 256);
    assert!(matches!(
        writer.circle(&circle),
        Err(SvgError::SizeOverflow { .. })
    ));
    let mut writer = GraphWriter::new(1_048_576, 256);
    writer.circle(&circle).unwrap();
    assert_eq!(graph_bytes(writer), bytes);
    let outcome =
        crate::policy::resolve_certified_operation(&CurveContext::APPROXIMATE_512, |policy| {
            policy.observe_approximate_512();
            Ok::<_, crate::CurveError>(build(policy))
        })
        .unwrap();
    assert_eq!(
        outcome.certainty,
        crate::CurveCertainty::Approximate512Consumed
    );
    let qualified = outcome.into_value();
    assert!(qualified.native_parallel_normal_definition().is_none());
    let mut writer = GraphWriter::new(1_048_576, 256);
    assert!(matches!(
        writer.circle(&qualified),
        Err(SvgError::Unsupported(_))
    ));
}

/// At the origin of (t, t²), the half-unit parallel stalls but the source normal
/// still points up. Recover the center, three exact points and the same graph bytes.
#[test]
fn parallel_normal_frame_replay_accepts_a_regular_source_at_a_center_locus_cusp() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        // C(t)=(t,t^2), k(0)=2: its distance-1/2 parallel has zero
        // derivative at t=0, while the original source normal stays regular.
        let source = QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(1 / 2), r!(0)), pt!(1, 1));
        let support = source.parallel_left(r!(1 / 2)).unwrap();
        assert_eq!(
            decided_ok(support.parallel_derivative_scale_sign(&r!(0).into(), &policy)),
            hyperreal::RealSign::Zero
        );
        let circle = decided_ok(
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                support,
                r!(0).into(),
                r!(2),
                false,
                &policy,
            ),
        )
        .unwrap();
        let mut writer = GraphWriter::new(1_048_576, 256);
        writer.circle(&circle).unwrap();
        let bytes = graph_bytes(writer);
        let restored = decoded_circle(&bytes, 256).unwrap();
        assert_eq!(
            decided_ok(restored.center_point_evidence(&policy))
                .same_point(&Point2::new(r!(0), r!(1 / 2)).into(), &policy),
            Classification::Decided(true)
        );
        for (parameter, x, y) in [
            (r!(0), r!(0), r!(5 / 2)),
            (r!(1 / 2), r!(-2), r!(1 / 2)),
            (r!(1), r!(0), r!(-3 / 2)),
        ] {
            assert_eq!(
                decided_ok(restored.point_evidence_at(&parameter, &policy))
                    .same_point(&Point2::new(x, y).into(), &policy),
                Classification::Decided(true)
            );
        }
        let mut writer = GraphWriter::new(1_048_576, 256);
        writer.circle(&restored).unwrap();
        assert_eq!(graph_bytes(writer), bytes);
    }
}

/// The horizontal chord and the zero-distance parallel both give an
/// upward initial radius. A refused frame slot must leave no reusable
/// index. A fresh writer must share the support and recover the left half.
fn check_frame_slot(circle: BezierAlgebraicCuspSemicircle2) {
    use crate::test_support::assert_same_point;
    let mut writer = prepared();
    writer.parallels.reserve(1);
    writer.parallel_sources.reserve(1);
    refused(storage::with_refused_workspace(1, 0, || {
        writer.circle(&circle)
    }));
    assert!(writer.circles.is_empty());

    let mut retry = prepared();
    let index = retry.circle(&circle).unwrap();
    assert_eq!(retry.circle(&circle).unwrap(), index);
    assert_eq!(retry.count, index + 1);
    assert_eq!(retry.point_depths[index as usize], 1);
    let bytes = graph_bytes(retry);
    let restored = decoded_circle(&bytes, 1).unwrap();
    for (value, expected) in [
        (r!(0), pt!(0, 1)),
        (r!(1 / 2), pt!(-1, 0)),
        (r!(1), pt!(0, -1)),
    ] {
        assert_same_point(
            &decided_ok(restored.point_evidence_at(&value, &CurveContext::STRICT)),
            &expected.into(),
            &CurveContext::STRICT,
        );
    }
    let mut again = prepared();
    again.circle(&restored).unwrap();
    assert_eq!(graph_bytes(again), bytes);
}

/// Refuse the frame after writing its center, directed chord and signed radius.
#[test]
fn chord_circle_storage() {
    let policy = &CurveContext::STRICT;
    let anchor = decided_ok(crate::BezierAlgebraicChord2::try_new(
        pt!(0, 0).into(),
        pt!(1, 0).into(),
        policy,
    ));
    check_frame_slot(
        decided_ok(
            BezierAlgebraicCuspSemicircle2::from_retained_center_and_chord_normal(
                pt!(0, 0).into(),
                anchor,
                r!(1),
                false,
                policy,
            ),
        )
        .unwrap(),
    );
}

/// Refuse the frame after writing the selected center on its parallel.
#[test]
fn parallel_circle_storage() {
    check_frame_slot(unit_parallel_circle());
}

/// Refuse the index of the mapped cut at (-1,0). Reuse its evidence
/// for two ranges and check the reversed traversal after replay.
#[test]
fn circle_contact_storage() {
    use crate::bezier_offset::{
        BezierAlgebraicCuspSemicircleContactLocation2, CircleParameterDefinition2,
    };
    use crate::test_support::assert_same_point;
    let policy = &CurveContext::STRICT;
    let circle = unit_parallel_circle();
    let other = QuadraticBezier2::new(pt!(-1, -1), pt!(-1, 0), pt!(-1, 1))
        .parallel_left(r!(0))
        .unwrap();
    let cut = decided_ok(circle.replay_parameter_definition(
        CircleParameterDefinition2::ParallelNormal {
            parallel: other.clone(),
            parameter: r!(1 / 2).into(),
            radial_distance: r!(1),
            location: BezierAlgebraicCuspSemicircleContactLocation2::Interior,
        },
        policy,
    ));
    assert!(cut.replay_storage_key().is_some());
    let start = decided_ok(
        circle.replay_parameter_definition(CircleParameterDefinition2::Exact(r!(0)), policy),
    );
    let range = |reversed| {
        decided_ok(BezierAlgebraicCuspSemicircleFragment2::try_new(
            circle.clone(),
            start.clone(),
            cut.clone(),
            reversed,
            policy,
        ))
    };
    let forward = range(false);
    let mut writer = prepared();
    writer.circle(&circle).unwrap();
    writer.parallel(&other).unwrap();
    refused(storage::with_refused_workspace(1, 0, || {
        writer.circle_fragment(&forward)
    }));
    assert!(writer.circle_parameters.is_empty());

    let mut writer = prepared();
    let first = writer.circle_fragment(&forward).unwrap();
    let second = writer.circle_fragment(&range(true)).unwrap();
    assert_eq!(writer.circle_parameters.len(), 1);
    let bytes = graph_bytes(writer);
    let mut reader = ExactReader::new(&bytes, 16384);
    let definitions = read_definitions(&mut reader, 1, 64).unwrap();
    assert!(reader.is_empty());
    let a = curve_reference(&definitions, first as usize).unwrap();
    let b = curve_reference(&definitions, second as usize).unwrap();
    assert_same_point(&a.start(), &pt!(0, 1).into(), policy);
    assert_same_point(&a.end(), &pt!(-1, 0).into(), policy);
    assert_same_point(&b.start(), &pt!(-1, 0).into(), policy);
    assert_same_point(&b.end(), &pt!(0, 1).into(), policy);
}
