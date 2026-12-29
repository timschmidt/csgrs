//! Replay selected polynomial graph records and check their source and chart identities.

use super::*;
use hypersolve::bivariate_topology::BivariateTopologyError;

/// Decompose the parabola y = x² − 1/2 in the closed square [-1, 1]².
fn source() -> PolynomialCurveSet2 {
    let equation = hypersolve::BivariatePolynomial::new(vec![
        vec![Real::one(), Real::from(2)],
        vec![],
        vec![Real::from(-2)],
    ]);
    let domain = BivariateCurveDomain {
        first: [(-1).into(), 1.into()],
        second: [(-1).into(), 1.into()],
    };
    PolynomialCurveSet2::from_topology(
        decompose_bivariate_curve(&equation, &domain, BivariateTopologyConfig::default()).unwrap(),
        AlgebraicFiberRootIsolationConfig::default(),
    )
    .unwrap()
}

/// Prefix the definition count, decode with the fixture limits and require exact
/// byte consumption on success.
fn read(bytes: &[u8], count: u32) -> SvgResult<Vec<Definition>> {
    let mut input = count.to_be_bytes().to_vec();
    input.extend_from_slice(bytes);
    let mut reader = ExactReader::new(&input, 1_048_576);
    let definitions = read_definitions(&mut reader, 256, 64)?;
    assert!(reader.is_empty());
    Ok(definitions)
}

/// Check restored endpoint incidence and source topology, then corrupt each
/// source, slab, root and trim reference independently.
#[test]
fn polynomial_records_rebuild_topology_and_check_every_reference() {
    let source = source();
    let curve = &source.curves()[0];
    let mut writer = GraphWriter::new(1_048_576, 256);
    let reference = writer.curve(curve).unwrap();
    let decoded = read(&writer.writer.bytes, writer.count).unwrap();
    let restored = curve_reference(&decoded, reference as usize).unwrap();
    assert!(restored.start().coincides_with(&curve.start()).unwrap());
    assert!(restored.end().coincides_with(&curve.end()).unwrap());
    assert_eq!(
        restored.polynomial_branch().unwrap().topology(),
        source.topology()
    );
    // This untransformed record has five u32 fields, a traversal byte,
    // an empty map collection, and an absent-transform byte after its tag.
    let offset = writer.writer.bytes.len() - 27;
    assert_eq!(writer.writer.bytes[offset], POLYNOMIAL_BRANCH);
    for (field, invalid) in [(1, u32::MAX), (5, 99), (9, 99), (13, 0), (17, 0)] {
        let mut bytes = writer.writer.bytes.clone();
        bytes[offset + field..offset + field + 4].copy_from_slice(&invalid.to_be_bytes());
        assert!(matches!(
            read(&bytes, writer.count),
            Err(SvgError::MalformedInput(_))
        ));
    }
}

/// Distinguish a serialized degree limit from an exhausted caller work budget.
/// The original record must still replay after the budget scope ends.
#[test]
fn polynomial_replay_retains_typed_limits_and_allows_retry() {
    let source = source();
    let mut writer = GraphWriter::new(1_048_576, 256);
    writer
        .polynomial_source(source.curves()[0].polynomial_branch().unwrap())
        .unwrap();
    let mut limited = writer.writer.bytes.clone();
    // The seven declared construction/evaluation limits terminate this source.
    let config = limited.len() - 7 * 4;
    limited[config..config + 4].copy_from_slice(&0_u32.to_be_bytes());
    assert!(matches!(
        read(&limited, writer.count),
        Err(SvgError::PolynomialTopology(
            BivariateTopologyError::DegreeLimit
        ))
    ));
    let denied =
        hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
            assert!(matches!(
                read(&writer.writer.bytes, writer.count),
                Err(SvgError::PolynomialTopology(
                    BivariateTopologyError::BudgetExhausted
                ))
            ));
        });
    assert!(denied.result.is_err());
    assert!(read(&writer.writer.bytes, writer.count).is_ok());
}

/// A zero polynomial fails topology admission even when no branch refers to it.
#[test]
fn unused_polynomial_sources_are_validated() {
    let mut writer = GraphWriter::new(1_048_576, 256);
    writer.begin(POLYNOMIAL_SOURCE).unwrap();
    writer
        .polynomial(&hypersolve::BivariatePolynomial::new(vec![vec![
            Real::zero(),
        ]]))
        .unwrap();
    for value in [-1, 1, -1, 1] {
        writer.writer.write_real(&Real::from(value)).unwrap();
    }
    for limit in [8, 128, 128, 128, 64, 128, 64] {
        writer.writer.write_len(limit).unwrap();
    }
    assert!(matches!(
        read(&writer.writer.bytes, writer.count),
        Err(SvgError::PolynomialTopology(
            BivariateTopologyError::ZeroPolynomial
        ))
    ));
}

/// The vertical line x = 0 exists in an exchanged chart. Its arc indices
/// cannot select an ordinary arc in the original chart.
#[test]
fn exchanged_components_cannot_supply_invalid_original_graph_indices() {
    // This source has a complete vertical interval but no ordinary graph arc.
    // Its exchanged branch's (0,0) must not validate a source-chart reference.
    let mut writer = GraphWriter::new(1_048_576, 256);
    let source = writer.begin(POLYNOMIAL_SOURCE).unwrap();
    writer
        .polynomial(&hypersolve::BivariatePolynomial::new(vec![
            vec![],
            vec![Real::one()],
        ]))
        .unwrap();
    for value in [-1, 1, -1, 1] {
        writer.writer.write_real(&Real::from(value)).unwrap();
    }
    for limit in [8, 128, 128, 128, 64, 128, 64] {
        writer.writer.write_len(limit).unwrap();
    }
    let start = writer.scalar_parameter(&Real::from(-1).into()).unwrap();
    let end = writer.scalar_parameter(&Real::one().into()).unwrap();
    writer.begin(POLYNOMIAL_BRANCH).unwrap();
    for index in [source, 0, 0, start, end] {
        writer.writer.write_u32(index).unwrap();
    }
    writer.writer.write_bool(false).unwrap();
    writer.writer.write_len(0).unwrap();
    writer.writer.write_bool(false).unwrap();
    assert!(matches!(
        read(&writer.writer.bytes, writer.count),
        Err(SvgError::MalformedInput(_))
    ));
}

/// Refuse the topology table after encoding the parabola. Retry
/// with a translated branch and its source in the same graph. Their
/// shared topology must not merge their distinct image maps.
#[test]
fn polynomial_source_storage() {
    use crate::{Point2, test_support::assert_same_point};
    use hypersolve::BivariatePolynomial;
    let set = source();
    let curve = &set.curves()[0];
    let map = RationalMap2::new(
        [
            BivariatePolynomial::new(vec![vec![r!(3)], vec![r!(1)]]),
            BivariatePolynomial::new(vec![vec![r!(0), r!(1)]]),
        ],
        BivariatePolynomial::new(vec![vec![r!(1)]]),
    );
    let image = curve.rational_image(&map).unwrap();
    let mut writer = prepared();
    refused(storage::with_refused_workspace(1, 0, || {
        writer.curve(&image)
    }));
    assert!(writer.polynomial_sources.is_empty());
    assert_eq!(writer.count, 1);

    let mut writer = prepared();
    let translated = writer.curve(&image).unwrap();
    let original = writer.curve(curve).unwrap();
    assert_eq!(writer.polynomial_sources.len(), 1);
    let decoded = read(&writer.writer.bytes, writer.count).unwrap();
    let first = curve_reference(&decoded, translated as usize).unwrap();
    let second = curve_reference(&decoded, original as usize).unwrap();
    let a = first.polynomial_branch().unwrap();
    let b = second.polynomial_branch().unwrap();
    assert!(std::ptr::eq(a.topology(), b.topology()));
    assert_eq!(a.topology(), set.topology());
    assert_eq!(a.rational_maps(), &[map]);
    assert!(b.rational_maps().is_empty());
    for (branch, x) in [(first, 3), (second, 0)] {
        let actual = branch.point_at(&r!(0).into()).unwrap();
        assert_same_point(
            &actual,
            &Point2::new(Real::from(x), r!(-1 / 2)).into(),
            &CurveContext::STRICT,
        );
    }
}

/// A failed chart or image allocation is a replay blocker. Reusing
/// the same bytes must restore both the map and the reversed traversal.
#[test]
fn polynomial_replay_owners() {
    let source = crate::test_support::polynomial_diagonal();
    let map = crate::test_support::decided(RationalMap2::from_affine(
        &[1, 0, 0, 1, 3, 2].map(Real::from),
    ));
    let curve = source.rational_image(&map).unwrap().reversed().unwrap();
    let mut writer = prepared();
    let index = writer.curve(&curve).unwrap();
    let replay = || read(&writer.writer.bytes, writer.count);
    refused(storage::interrupt_owner::<
        crate::curve::PolynomialCurveSource2,
        _,
    >(0, None, replay));
    let denied = storage::interrupt_owner::<[RationalMap2], _>(0, None, replay);
    assert!(matches!(
        denied,
        Err(SvgError::Exact(ExactCurveError::Blocked(b)))
            if b.operation() == CurveOperation2::Evaluation
                && b.family() == Some(crate::CurveFamily2::ImplicitPolynomial)
                && b.reason() == crate::UncertaintyReason::StorageUnavailable
    ));
    let definitions = replay().unwrap();
    let restored = curve_reference(&definitions, index as usize).unwrap();
    let branch = restored.polynomial_branch().unwrap();
    assert!(branch.is_reversed());
    assert_eq!(branch.rational_maps(), std::slice::from_ref(&map));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        use crate::test_support::{assert_same_point, point};
        assert_same_point(&restored.start(), &point(4, 3).into(), &policy);
        assert_same_point(&restored.end(), &point(2, 1).into(), &policy);
    }
    let mut again = prepared();
    assert_eq!(again.curve(restored).unwrap(), index);
    assert_eq!(again.writer.bytes, writer.writer.bytes);
}

/// Revalidate a supplied similarity instead of trusting an encoded
/// transform flag. A symbolic identity, a genuine shear and a proved
/// reflection must yield distinct replay outcomes.
#[test]
fn polynomial_similarity_replay_keeps_unresolved_signs() {
    let mut graph = GraphWriter::new(1_048_576, 256);
    let reference = graph.curve(&source().curves()[0]).unwrap();
    assert_eq!(graph.writer.bytes.pop(), Some(0));
    graph.writer.write_bool(true).unwrap();
    let header = graph.writer.bytes.len();
    let mut replay = |shear: Real| {
        graph.writer.bytes.truncate(header);
        for value in [
            Real::one(),
            shear,
            Real::zero(),
            -Real::one(),
            Real::zero(),
            Real::one(),
        ] {
            graph.writer.write_real(&value).unwrap();
        }
        read(&graph.writer.bytes, graph.count)
    };
    assert!(
        matches!(replay(crate::test_support::terminally_unresolved_zero()),
        Err(SvgError::Exact(ExactCurveError::Blocked(b)))
            if b.operation()==CurveOperation2::Construction && b.family().is_none()
                && b.reason()==crate::UncertaintyReason::RealSign)
    );
    assert!(matches!(
        replay(Real::one()),
        Err(SvgError::Exact(ExactCurveError::Invalid {
            cause: crate::CurveError::InvalidSimilarityTransform,
            ..
        }))
    ));
    let decoded = replay(Real::zero()).unwrap();
    let curve = curve_reference(&decoded, reference as usize).unwrap();
    let map = curve
        .polynomial_branch()
        .unwrap()
        .image_transform()
        .unwrap();
    assert!(map.reverses_orientation());
    assert_eq!(map.scale(), &Real::one());
}
