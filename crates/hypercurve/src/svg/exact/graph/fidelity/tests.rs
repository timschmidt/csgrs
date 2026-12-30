//! Exercise graph replay from serialized construction data with independent reader limits.

use super::*;

/// Inspect the four source definitions separately. A bad axis fails
/// framing, while a false traversal requires checking the endpoint order.
#[test]
fn chord_source_admission_and_strict_order() {
    use super::super::super::decode_bytes;
    use crate::Point2;
    let chord = Curve2::try_line(pt!(0, 0).into(), pt!(3, 4).into()).unwrap();
    let path = CurvePath2::try_new(vec![chord]).unwrap();
    let wire = encode_path(&path, 4096, 8).unwrap();
    let mut bytes = decode_bytes(wire.strip_prefix(PREFIX).unwrap(), 4096).unwrap();
    let inspect = |bytes: &[u8]| {
        Curve2::inspect_native_parallel_fidelity_definition(
            &encode_bytes(PREFIX, bytes).unwrap(),
            4096,
        )
    };
    let read = |bytes: &[u8]| decode_path(bytes, 4096, 8, 8);
    assert!(read(&bytes).is_ok());
    let shape = inspect(&bytes).unwrap();
    assert_eq!(shape.records, 4 + 2 + 3 + 1);
    assert_eq!(shape.dependency_depth, 0);
    // Wrap the range with a unit vector. Both signs have unit length,
    // but only the forward one can witness this traversal.
    for sign in [1, -1] {
        let mut writer = ExactWriter::new(4096);
        writer.write_bytes(MAGIC).unwrap();
        writer.write_len(5).unwrap();
        writer.write_bytes(&bytes[8..bytes.len() - 8]).unwrap();
        writer.write_u8(points::CHORD_UNIT_TANGENT).unwrap();
        writer.write_u32(3).unwrap();
        writer.write_real(&(Real::from(sign) * r!(3 / 5))).unwrap();
        writer.write_real(&(Real::from(sign) * r!(4 / 5))).unwrap();
        writer.write_len(1).unwrap();
        writer.write_u32(4).unwrap();
        let wrapped = inspect(&writer.bytes).unwrap();
        assert_eq!(wrapped.records, shape.records + 2);
        assert_eq!(wrapped.dependency_depth, 0);
        assert_eq!(read(&writer.bytes).is_ok(), sign == 1);
    }
    // The final range precedes the path length and one curve reference.
    let order = bytes.len() - 9;
    bytes[order] ^= 1;
    assert!(inspect(&bytes).is_ok());
    assert!(read(&bytes).is_err());
    bytes[order] ^= 1;
    bytes[order - 1] = 2;
    assert!(matches!(inspect(&bytes), Err(SvgError::MalformedInput(_))));
    assert!(read(&bytes).is_err());
}

/// Refuse the first point, support and retained curve map entries
/// separately. Discard each incomplete graph and retry the same source.
#[test]
fn chord_source_map_slots() {
    use crate::Point2;
    let chord = Curve2::try_line(pt!(0, 0).into(), pt!(3, 4).into()).unwrap();
    for skip in 0..3 {
        let mut graph = GraphWriter::new(4096, 8);
        graph.writer.bytes.reserve(4096);
        graph.point_depths.reserve(4);
        refused(storage::with_refused_workspace(1, skip, || {
            graph.curve(&chord)
        }));
        assert_eq!(graph.points.is_empty(), skip == 0);
        assert_eq!(graph.chords.is_empty(), skip < 2);
        assert!(graph.retained_curves.is_empty());
    }
    let mut graph = GraphWriter::new(4096, 8);
    assert_eq!(graph.curve(&chord).unwrap(), 3);
    assert_eq!(graph.curve(&chord).unwrap(), 3);
    assert_eq!(graph.count, 4);
}

/// Fit a bent quadratic and retain its first span with a same-parameter error certificate.
fn fixture() -> Curve2 {
    let source = crate::QuadraticBezier2::new(
        crate::Point2::from_values(0, 0),
        crate::Point2::from_values(1, 0),
        crate::Point2::from_values(1, 1),
    );
    let path = CurvePath2::try_new(vec![source.try_into().unwrap()]).unwrap();
    let options =
        BezierParallelVerificationOptions::try_new((Real::one() / Real::from(20)).unwrap(), 16)
            .unwrap();
    path.approximate_parallel_blend2d_certified((Real::one() / Real::from(10)).unwrap(), &options)
        .unwrap()
        .path()
        .curves()[0]
        .clone()
}

/// Encode one fidelity root, overriding individual wire values to exercise admission and proof replay.
fn recipe(
    source_index: Option<usize>,
    start: Option<Real>,
    bound: Option<Real>,
    qualified: Option<bool>,
    depth_request: Option<usize>,
) -> Vec<u8> {
    let curve = fixture();
    let (receipt, _) = curve.parallel_fidelity_replay().unwrap();
    let mut writer = GraphWriter::new(1_048_576, 256);
    let construction = if qualified.is_some() || depth_request.is_some() {
        let old = &receipt.source.construction;
        let flag = OnceLock::new();
        flag.set(qualified.unwrap_or(*old.qualified.get().unwrap()))
            .unwrap();
        crate::storage::share(ParallelFidelityConstruction2 {
            path: old.path.clone(),
            distance: old.distance.clone(),
            max_verification_depth: depth_request.unwrap_or(old.max_verification_depth),
            qualified: flag,
        })
        .unwrap()
    } else {
        receipt.source.construction.clone()
    };
    let source = writer.fidelity_construction(&construction).unwrap();
    let candidate = writer
        .native_curve(receipt.candidate.as_ref().unwrap())
        .unwrap();
    writer.begin(ROOT).unwrap();
    writer.writer.write_u32(source).unwrap();
    writer
        .writer
        .write_len(source_index.unwrap_or(receipt.source.index))
        .unwrap();
    writer.writer.write_u32(candidate).unwrap();
    writer
        .writer
        .write_real(&start.unwrap_or_else(|| receipt.source_range.start().clone()))
        .unwrap();
    writer
        .writer
        .write_real(receipt.source_range.end())
        .unwrap();
    writer.writer.write_bool(true).unwrap();
    writer
        .writer
        .write_real(&bound.unwrap_or_else(|| receipt.error_bound.clone()))
        .unwrap();
    let mut bytes = writer.count.to_be_bytes().to_vec();
    bytes.extend(writer.writer.bytes);
    bytes
}

/// Use separate definition and verifier depth limits with a one-mebibyte reader budget.
fn read(bytes: &[u8], depth: usize, verification: usize) -> SvgResult<Vec<Definition>> {
    super::super::read_definitions(&mut ExactReader::new(bytes, 1_048_576), depth, verification)
}

#[test]
/// Reject a missing source, exterior trim, negative bound, and unknown tag through their respective error paths.
fn fidelity_replay_rejects_invalid_sources_ranges_and_error_bounds() {
    assert!(matches!(
        read(&recipe(Some(3), None, None, None, None), 256, 64),
        Err(SvgError::MalformedInput(_))
    ));
    assert!(matches!(
        read(
            &recipe(None, Some(Real::from(2)), None, None, None),
            256,
            64
        ),
        Err(SvgError::Exact(_))
    ));
    assert!(matches!(
        read(&recipe(None, None, Some(-Real::one()), None, None), 256, 64),
        Err(SvgError::Exact(_))
    ));
    let mut bytes = recipe(None, None, None, None, None);
    bytes[4] = 255;
    assert!(matches!(
        read(&bytes, 256, 64),
        Err(SvgError::Unsupported(_))
    ));
}

/// Decoding a pointwise certificate must preserve an undecided tolerance sign as a construction blocker.
#[test]
fn fidelity_replay_preserves_an_undecided_error_bound() {
    let bound = crate::test_support::terminally_unresolved_zero();
    let bytes = recipe(None, None, Some(bound), None, None);
    assert!(matches!(
        read(&bytes, 256, 64),
        Err(SvgError::Exact(ExactCurveError::Blocked(blocker)))
            if blocker.operation() == CurveOperation2::Construction
                && blocker.reason() == crate::UncertaintyReason::RealSign
    ));
}

#[test]
/// The reader limits proof work even when the writer requests a much larger depth. Retry the same bytes.
fn fidelity_verification_depth_is_an_actual_replay_limit_and_retry_succeeds() {
    let bytes = recipe(None, None, None, None, Some(u32::MAX as usize));
    assert!(matches!(
        read(&bytes, 256, 1),
        Err(SvgError::SizeOverflow {
            limit: "parallel verification depth"
        })
    ));
    let definitions = read(&bytes, 256, 64).unwrap();
    let Definition::Curve(curve) = definitions.last().unwrap() else {
        panic!("checked curve")
    };
    let receipt = curve.parallel_fidelity().unwrap();
    assert_eq!(receipt.construction_depth_request(), u32::MAX as usize);
    assert!(receipt.verification_leaf_count() > 1);
    assert_eq!(
        receipt.construction_certainty(),
        crate::CurveCertainty::Certified
    );
}

#[test]
/// Enforce graph depth before replay and preserve historical approximate qualification after a strict proof.
fn fidelity_dependency_depth_and_weaker_qualification_are_preserved() {
    let bytes = recipe(None, None, None, Some(true), None);
    assert!(matches!(
        read(&bytes, 1, 64),
        Err(SvgError::SizeOverflow {
            limit: "retained fidelity definition depth"
        })
    ));
    let definitions = read(&bytes, 256, 64).unwrap();
    let Definition::Curve(curve) = definitions.last().unwrap() else {
        panic!("checked curve")
    };
    // A strict recheck is still required. A weaker historical qualification is
    // retained rather than silently upgraded or used to authorize verification.
    assert_eq!(
        curve.parallel_fidelity().unwrap().construction_certainty(),
        crate::CurveCertainty::Approximate512Consumed
    );
}

#[test]
/// A pre-cancelled work scope rejects replay. A fresh unbounded attempt on the same bytes succeeds.
fn fidelity_replay_observes_cancellation_and_does_not_poison_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let bytes = recipe(None, None, None, None, None);
    let token = CancellationToken::new();
    token.cancel();
    let mut blocked = false;
    let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        blocked = matches!(read(&bytes,256,64),Err(SvgError::Exact(ExactCurveError::Blocked(blocker))) if blocker.reason()==crate::UncertaintyReason::BudgetExhausted);
    });
    assert!(blocked);
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(read(&bytes, 256, 64).is_ok());
}

/// Two consecutive line segments with a common left normal. The second
/// output depends on the complete path through source index one.
fn exact_lines() -> Curve2 {
    use crate::{LineSeg2, Point2};
    let a = LineSeg2::try_new(pt!(0, 0), pt!(1, 0)).unwrap();
    let b = LineSeg2::try_new(pt!(1, 0), pt!(3, 0)).unwrap();
    let path = CurvePath2::try_new(vec![a.try_into().unwrap(), b.try_into().unwrap()]).unwrap();
    let options = BezierParallelVerificationOptions::try_new(r!(1 / 20), 8).unwrap();
    path.approximate_parallel_blend2d_certified(r!(2), &options)
        .unwrap()
        .path()
        .curves()[1]
        .clone()
}

/// Refuse the two source references before encoding any source. Retry
/// the same input, then check the rebuilt path and the selected index.
#[test]
fn fidelity_construction_slots() {
    let curve = exact_lines();
    let (receipt, _) = curve.parallel_fidelity_replay().unwrap();
    let construction = &receipt.source.construction;
    let mut writer = GraphWriter::new(1_048_576, 256);
    refused(crate::storage::with_refused_workspace(2, 0, || {
        writer.fidelity_construction(construction)
    }));
    assert_eq!(writer.count, 0);
    let index = writer.fidelity_construction(construction).unwrap();
    assert_eq!(index, 2);
    let encoded = curve.to_native_parallel_fidelity_definition().unwrap();
    let query = || Curve2::from_native_parallel_fidelity_definition(&encoded, Default::default());
    refused(crate::storage::with_refused_workspace(2, 0, query));
    let result = query().unwrap();
    let receipt = result.parallel_fidelity().unwrap();
    assert_eq!(receipt.source_path().curves().len(), 2);
    assert_eq!(receipt.source_curve_index(), 1);
    assert_eq!(receipt.source_distance(), &r!(2));
    assert_eq!(receipt.error_bound(), r!(0));
    assert_eq!(
        result.to_native_parallel_fidelity_definition().unwrap(),
        encoded
    );
}

/// A refused single-source proof path must not reach the offset
/// kernel. Retry the exact same root after restoring storage.
#[test]
fn fidelity_exact_root_slot() {
    let curve = exact_lines();
    let (receipt, _) = curve.parallel_fidelity_replay().unwrap();
    let definitions = [
        Definition::FidelityConstruction(receipt.source.construction.clone()),
        Definition::Curve(Curve2::try_from(curve.geometry().unwrap().clone()).unwrap()),
    ];
    let mut writer = ExactWriter::new(1_048_576);
    writer.write_u32(0).unwrap();
    writer.write_len(1).unwrap();
    writer.write_u32(1).unwrap();
    writer.write_real(&r!(0)).unwrap();
    writer.write_real(&r!(1)).unwrap();
    writer.write_bool(false).unwrap();
    writer.write_real(&r!(0)).unwrap();
    let query = || {
        read_root(
            &mut ExactReader::new(&writer.bytes, 1_048_576),
            &definitions,
            &[1, 0],
            2,
            8,
        )
    };
    refused(crate::storage::with_refused_workspace(1, 0, query));
    let (Definition::Curve(result), depth) = query().unwrap() else {
        panic!("verified exact root")
    };
    assert_eq!(depth, 2);
    let receipt = result.parallel_fidelity().unwrap();
    assert_eq!(receipt.verification_leaf_count(), 0);
    assert_eq!(receipt.metric(), CurveParallelFidelityMetric2::ExactImage);
    use crate::Point2;
    assert!(result.start().coincides_with(&pt!(1, 2).into()).unwrap());
    assert!(result.end().coincides_with(&pt!(3, 2).into()).unwrap());
}

/// Refuse the decoded byte buffer on inspection and replay, and
/// distinguish configured byte limits from unavailable storage.
#[test]
fn fidelity_payload_slots() {
    let encoded = exact_lines()
        .to_native_parallel_fidelity_definition()
        .unwrap();
    let length = encoded.strip_prefix("4:").unwrap().len() / 2;
    let inspect = || Curve2::inspect_native_parallel_fidelity_definition(&encoded, length);
    let replay = || Curve2::from_native_parallel_fidelity_definition(&encoded, Default::default());
    assert!(matches!(
        Curve2::inspect_native_parallel_fidelity_definition(&encoded, length - 1),
        Err(SvgError::SizeOverflow { .. })
    ));
    refused(crate::storage::with_refused_workspace(length, 0, inspect));
    refused(crate::storage::with_refused_workspace(length, 0, replay));
    assert_eq!(inspect().unwrap().records, 10);
    assert_eq!(
        replay()
            .unwrap()
            .to_native_parallel_fidelity_definition()
            .unwrap(),
        encoded
    );
}

/// Refuse the writer's first depth entry, source map and encoded
/// string. Byte limits remain independent of the allocator.
#[test]
fn fidelity_graph_slots() {
    let curve = exact_lines();
    let receipt = curve.parallel_fidelity().unwrap();
    let mut graph = GraphWriter::new(1_048_576, 256);
    refused(storage::with_refused_workspace(1, 0, || {
        graph.begin(NATIVE_CURVE)
    }));
    assert_eq!(graph.count, 0);
    assert!(graph.writer.bytes.is_empty());
    assert!(graph.point_depths.is_empty());
    // Use a fresh graph for retries after any partially written node.
    let source = receipt.source_curve();
    let mut graph = GraphWriter::new(1_048_576, 256);
    graph.writer.bytes.reserve(1024);
    graph.point_depths.reserve(1);
    refused(storage::with_refused_workspace(1, 0, || {
        graph.curve(source)
    }));
    assert!(graph.sources.is_empty());
    let encode = || curve.to_native_parallel_fidelity_definition();
    let encoded = encode().unwrap();
    refused(storage::with_refused_workspace(encoded.len(), 0, encode));
    assert_eq!(encode().unwrap(), encoded);
    let mut writer = ExactWriter::new(4);
    refused(storage::with_refused_workspace(4, 0, || {
        writer.write_u32(5)
    }));
    assert!(writer.bytes.is_empty());
    writer.write_u32(5).unwrap();
    assert!(matches!(
        writer.write_u8(3),
        Err(SvgError::SizeOverflow { .. })
    ));
    assert_eq!(writer.bytes, 5u32.to_be_bytes());
}

/// A single native line needs a definition, a depth, then a path
/// reference. The compound reader must also check the outer path list.
#[test]
fn fidelity_byte_and_table_slots() {
    let curve = exact_lines();
    let source = curve.parallel_fidelity().unwrap().source_curve().clone();
    let path = CurvePath2::try_new(vec![source.clone()]).unwrap();
    let one = encode_path(&path, 1_048_576, 256).unwrap();
    let bytes =
        super::super::super::decode_bytes(one.strip_prefix(PREFIX).unwrap(), 1_048_576).unwrap();
    let read_one = || decode_path(&bytes, 1_048_576, 256, 64);
    for i in 0..3 {
        refused(storage::with_refused_workspace(1, i, read_one));
    }
    assert_eq!(
        read_one().unwrap().curves()[0].geometry(),
        source.geometry()
    );
    let pair = [path.clone(), path];
    let encode = || encode_paths(&pair, 1_048_576, 256);
    refused(storage::with_refused_workspace(2, 0, encode));
    let two = encode().unwrap();
    let bytes =
        super::super::super::decode_bytes(two.strip_prefix(PATHS_PREFIX).unwrap(), 1_048_576)
            .unwrap();
    let read_pair = || decode_paths(&bytes, 1_048_576, 256, 64);
    for i in 0..5 {
        refused(storage::with_refused_workspace(1, i, read_pair));
    }
    let paths = read_pair().unwrap();
    assert_eq!(paths.len(), 2);
    assert_eq!(encode_paths(&paths, 1_048_576, 256).unwrap(), two);
}

/// Inspecting an encoded depth table and decoding a native array
/// both require checked slots. Header failures precede array growth.
#[test]
fn fidelity_replay_lists() {
    let encoded = exact_lines()
        .to_native_parallel_fidelity_definition()
        .unwrap();
    let inspect = || Curve2::inspect_native_parallel_fidelity_definition(&encoded, 1_048_576);
    refused(storage::with_refused_workspace(1, 0, inspect));
    assert_eq!(inspect().unwrap().dependency_depth, 2);
    let mut writer = ExactWriter::new(1_048_576);
    writer.write_reals(&[r!(7), r!(3)]).unwrap();
    let read = || ExactReader::new(&writer.bytes, 1_048_576).read_reals();
    refused(storage::with_refused_workspace(1, 0, read));
    assert_eq!(read().unwrap(), [r!(7), r!(3)]);
    let short = &writer.bytes[..4];
    assert!(matches!(
        ExactReader::new(short, 1_048_576).read_reals(),
        Err(SvgError::MalformedInput(_))
    ));
    assert!(matches!(
        ExactReader::new(short, 4).read_reals(),
        Err(SvgError::SizeOverflow { .. })
    ));
}

/// A verified fit needs the decoded path, its selected source and a
/// fresh receipt before publication. Retry the identical bytes after each refusal.
#[test]
fn fidelity_replay_owner_retry() {
    use crate::storage::interrupt_owner;
    let original = fixture();
    let bytes = original.to_native_parallel_fidelity_definition().unwrap();
    let read = || Curve2::from_native_parallel_fidelity_definition(&bytes, Default::default());
    refused(interrupt_owner::<ParallelFidelityConstruction2, _>(
        0, None, read,
    ));
    refused(interrupt_owner::<ParallelFidelitySource2, _>(0, None, read));
    refused(interrupt_owner::<ParallelFidelityReceipt2, _>(
        0, None, read,
    ));
    let restored = read().unwrap();
    let receipt = restored.parallel_fidelity().unwrap();
    assert_eq!(
        receipt.metric(),
        CurveParallelFidelityMetric2::SameParameterEuclidean
    );
    assert_eq!(receipt.source_curve_index(), 0);
    assert_eq!(receipt.error_bound(), r!(1 / 20));
    assert_eq!(
        restored.to_native_parallel_fidelity_definition().unwrap(),
        bytes
    );
}

/// The affine image is private until its replay step has storage. A second
/// attempt transports the original reference and records the same shear.
#[test]
fn fidelity_affine_owner_retry() {
    use crate::svg::{ExactAffine2, transform_curve};
    use crate::{CurveParallelFidelityTransform2, Point2};
    let curve = exact_lines();
    let shear = ExactAffine2 {
        m01: r!(1),
        ..ExactAffine2::identity()
    };
    let transform = || transform_curve(&curve, &shear);
    assert_eq!(
        storage::interrupt_owner::<ParallelFidelityStep2, _>(0, None, transform).unwrap_err(),
        SvgError::Exact(ExactCurveError::blocked(
            CurveOperation2::Transformation,
            curve.family(),
            crate::UncertaintyReason::StorageUnavailable
        ))
    );
    let images = transform().unwrap();
    let [image] = images.as_slice() else {
        panic!("one sheared line")
    };
    assert_eq!(image.start().coordinates(), Some(&pt!(3, 2)));
    assert_eq!(image.end().coordinates(), Some(&pt!(5, 2)));
    let receipt = image.parallel_fidelity().unwrap();
    assert_eq!(receipt.source_curve_index(), 1);
    assert!(
        matches!(receipt.image_transforms().unwrap().as_slice(),[CurveParallelFidelityTransform2::Affine(rows)] if **rows == [1,1,0,1,0,0].map(Real::from))
    );
    let bytes = image.to_native_parallel_fidelity_definition().unwrap();
    let read = || Curve2::from_native_parallel_fidelity_definition(&bytes, Default::default());
    assert!(
        matches!(storage::interrupt_owner::<ParallelFidelityStep2,_>(0,None,read), Err(SvgError::Exact(ExactCurveError::Blocked(b))) if b.reason()==crate::UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        read()
            .unwrap()
            .to_native_parallel_fidelity_definition()
            .unwrap(),
        bytes
    );
}
