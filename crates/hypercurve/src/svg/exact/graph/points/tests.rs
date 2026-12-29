//! Storage failures in exact point graphs must leave the source reusable.
use super::*;
use crate::test_support::{assert_same_point, displaced_point, point, weighted_cubic};
use hypersolve::BivariatePolynomial;

/// A single rational support must retain its owner, even with byte
/// and definition storage already available. Reuse the one record on retry.
#[test]
fn point_source_map_refusal() {
    let source = weighted_cubic();
    let mut graph = prepared();
    refused(storage::with_refused_workspace(1, 0, || {
        graph.point_source(&source)
    }));
    assert!(graph.point_sources.is_empty());
    let mut retry = prepared();
    assert_eq!(retry.point_source(&source).unwrap(), 0);
    assert_eq!(retry.point_source(&source).unwrap(), 0);
    assert_eq!(retry.count, 1);
}

/// Deny scheduling, cycle tracking and displacement sharing independently.
/// No root may be published. Retry with the identical oblique chord.
#[test]
fn point_traversal_and_displacement_slots() {
    let expected = point(4, 7);
    let image = displaced_point(&expected, &CurveContext::STRICT);
    for skip in 0..4 {
        let mut graph = prepared();
        refused(storage::with_refused_workspace(1, skip, || {
            graph.point(&image)
        }));
        assert!(graph.displacements.is_empty());
        assert!(graph.point_index(&image).is_err());
    }
    let mut graph = prepared();
    graph.writer.write_len(0).unwrap();
    let index = graph.point(&image).unwrap();
    assert_eq!(graph.point_depths[index as usize], 1);
    assert_eq!(graph.point(&image).unwrap(), index);
    assert_eq!(graph.displacements.len(), 1);
    graph.writer.bytes[..4].copy_from_slice(&graph.count.to_be_bytes());
    let mut reader = ExactReader::new(&graph.writer.bytes, 16384);
    let definitions = read_definitions(&mut reader, 1, 8).unwrap();
    assert!(reader.is_empty());
    let actual = point_reference(&definitions, index as usize).unwrap();
    assert_same_point(actual, &expected.into(), &CurveContext::STRICT);
}

/// An empty leading row requires only the outer allocation. Restore
/// a ragged power basis exactly after a refusal at that boundary.
#[test]
fn point_polynomial_rows() {
    let p = BivariatePolynomial::new(vec![vec![], vec![r!(2), r!(-3)], vec![], vec![r!(5)]]);
    let mut graph = prepared();
    graph.polynomial(&p).unwrap();
    let read = || -> SvgResult<_> {
        let mut reader = ExactReader::new(&graph.writer.bytes, 16384);
        let result = read_polynomial(&mut reader)?;
        assert!(reader.is_empty());
        Ok(result)
    };
    let mut reader = ExactReader::new(&graph.writer.bytes, 16384);
    refused(storage::with_refused_workspace(1, 0, || {
        read_polynomial(&mut reader)
    }));
    assert_eq!(reader.remaining(), graph.writer.bytes.len() - 8);
    assert_eq!(read().unwrap(), p);
}

/// Each coefficient requires a source reference and two polynomial
/// counts. Reject impossible counts before following the first reference.
#[test]
fn point_coefficient_count_limits() {
    let bytes = 2_u32.to_be_bytes();
    let read = |limit| {
        read_definition(
            SELECTED_POLYNOMIAL_ROOT,
            &mut ExactReader::new(&bytes, limit),
            &[],
            &[],
            8,
        )
    };
    assert!(matches!(read(27), Err(SvgError::SizeOverflow { .. })));
    assert!(matches!(read(28), Err(SvgError::MalformedInput(_))));
}

/// Share the source of a value and its complement. Check both quotients
/// after refusing the query map entry and reloading the definitions.
#[test]
fn point_query_map_refusal() {
    use crate::CurveParameter2;
    use crate::bezier_offset::PointFormSource2;
    use crate::selected_query_scalar::SelectedQueryScalar2;
    use crate::test_support::decided_ok;
    let form = PointFormSource2::new(
        point(0, 1).into(),
        BivariatePolynomial::new(vec![vec![r!(0), r!(1)]]),
        BivariatePolynomial::new(vec![vec![r!(4)]]),
    );
    let query = decided_ok(SelectedQueryScalar2::replay(form, &CurveContext::STRICT));
    let complement = CurveParameter2::from_polynomial_query(query.unit_complement());
    let parameter = CurveParameter2::from_polynomial_query(query);
    // Each grid has one row. The numerator stores two coefficients,
    // the denominator one. The last request inserts the query map entry.
    for (len, skip) in [(1, 0), (2, 0), (1, 1), (1, 2), (1, 3)] {
        let mut graph = prepared();
        refused(storage::with_refused_workspace(len, skip, || {
            graph.scalar_parameter(&parameter)
        }));
        assert!(graph.query_parameters.is_empty());
    }
    let mut graph = prepared();
    graph.writer.write_len(3).unwrap();
    assert_eq!(graph.scalar_parameter(&parameter).unwrap(), 1);
    assert_eq!(graph.scalar_parameter(&complement).unwrap(), 2);
    assert_eq!(graph.scalar_parameter(&parameter).unwrap(), 1);
    assert_eq!(graph.point_depths, [0, 1, 1]);
    let mut reader = ExactReader::new(&graph.writer.bytes, 16384);
    let definitions = read_definitions(&mut reader, 1, 8).unwrap();
    assert!(reader.is_empty());
    for (index, expected) in [(1, r!(1 / 4)), (2, r!(3 / 4))] {
        let parameter = scalar_parameter_reference(&definitions, index).unwrap();
        assert!(parameter.as_polynomial_query().is_some());
        assert!(parameter.compare(&expected.into()).unwrap().is_eq());
    }
}

/// Three coefficients of t² − 2 share a point, including the zero
/// coefficient. Refuse the definition copy before any record and then
/// the reference list after the source. Neither can publish the root.
/// Retry with the same source and verify its exact positive selector.
#[test]
fn point_coefficient_reference_slots() {
    use crate::Point2;
    let source = CurvePoint2::from(point(0, 0));
    let coefficients = [-2, 0, 1]
        .into_iter()
        .map(|c| {
            source
                .rational_form(
                    BivariatePolynomial::new(vec![vec![Real::from(c)]]),
                    BivariatePolynomial::new(vec![vec![r!(1)]]),
                )
                .unwrap()
        })
        .collect();
    let root = CurvePointDefinition2::SelectedPolynomialRoot {
        coefficients,
        root: hypersolve::IsolatedRootInterval {
            lower: r!(1),
            upper: r!(2),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap();
    let mut graph = prepared();
    assert_eq!(
        storage::with_refused_workspace(3, 0, || graph.point(&root)),
        Err(SvgError::Exact(ExactCurveError::blocked_unattributed(
            CurveOperation2::Evaluation,
            crate::UncertaintyReason::StorageUnavailable,
        )))
    );
    assert_eq!(graph.count, 0);
    assert!(graph.point_index(&root).is_err());
    let mut graph = prepared();
    refused(storage::with_refused_workspace(3, 1, || graph.point(&root)));
    assert_eq!(graph.count, 1);
    assert_eq!(graph.point_index(&source).unwrap(), 0);
    assert!(graph.point_index(&root).is_err());
    let mut graph = prepared();
    graph.writer.write_len(2).unwrap();
    assert_eq!(graph.point(&root).unwrap(), 1);
    assert_eq!(graph.point_depths, [0, 1]);
    let mut reader = ExactReader::new(&graph.writer.bytes, 16384);
    let definitions = read_definitions(&mut reader, 1, 8).unwrap();
    assert!(reader.is_empty());
    let result = point_reference(&definitions, 1).unwrap();
    assert_same_point(
        result,
        &Point2::new(r!(2).sqrt().unwrap(), r!(0)).into(),
        &CurveContext::STRICT,
    );
}

/// Two lazy endpoints share a directed support. Each must keep its own
/// graph index and projection when the original curve has already dropped.
#[test]
fn endpoint_slots_replay_independently() {
    let source = crate::QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 1))
        .parallel_left(Real::zero())
        .unwrap();
    let curve = Curve2::try_analytic_parallel(
        source,
        crate::BezierParameterRange2::try_new(
            crate::BezierParameter2::Exact(Real::zero()),
            crate::BezierParameter2::Exact(Real::one()),
        )
        .unwrap(),
    )
    .unwrap();
    let endpoints = [curve.start(), curve.end()];
    drop(curve);
    let mut graph = prepared();
    graph.writer.write_len(0).unwrap();
    let indices = endpoints.each_ref().map(|p| graph.point(p).unwrap());
    assert_ne!(indices[0], indices[1]);
    assert_eq!(
        indices,
        endpoints.each_ref().map(|p| graph.point(p).unwrap())
    );
    graph.writer.bytes[..4].copy_from_slice(&graph.count.to_be_bytes());
    let mut reader = ExactReader::new(&graph.writer.bytes, 16384);
    let definitions = read_definitions(&mut reader, 8, 8).unwrap();
    assert!(reader.is_empty());
    for (index, expected) in indices.into_iter().zip([point(0, 0), point(2, 1)]) {
        let actual = point_reference(&definitions, index as usize).unwrap();
        assert_same_point(actual, &expected.into(), &CurveContext::STRICT);
    }
}
