//! Distinguish record limits from unavailable export and replay buffers.

use super::*;
use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
use hypersolve::selected_polynomial_field::{
    SelectedPolynomialDefinition as Graph, SelectedPolynomialDefinitionNode as Node,
    SelectedPolynomialExportError as ExportError, SelectedPolynomialField,
    SelectedPolynomialNodeLimit, SelectedPolynomialRootDefinition, SelectedPolynomialValue,
};

/// Retain the selected axis x³ = 2 in (1, 2), without a scalar point shortcut.
fn native_value() -> SelectedPolynomialValue {
    let source = support::cbrt2();
    let unit = support::constant(1, Real::one());
    let field = support::decided(RecursiveQuadraticField::base(
        vec![source.clone()],
        unit.clone(),
        unit,
    ))
    .unwrap();
    let x = support::decided(field.retained_root_value(&source)).unwrap();
    SelectedPolynomialField::from_recursive(field)
        .unwrap()
        .import_recursive(&x)
        .unwrap()
}

/// Verify the sheet and defining equation independently of the replayed node indices.
pub(super) fn check_cube_root(x: &SelectedPolynomialValue, policy: &Context) {
    let cube = x.multiply(x).unwrap().multiply(x).unwrap();
    let residual = cube
        .subtract(&x.field().constant(2.into()).unwrap())
        .unwrap();
    assert_eq!(
        support::decided(residual.sign(policy).unwrap()),
        RealSign::Zero
    );
    assert_eq!(
        support::decided(x.sign(policy).unwrap()),
        RealSign::Positive
    );
}

/// Refuse the last index list and the source record layout separately.
/// Re-export all occurrences at the exact distinct-record limit and replay the shared value.
#[test]
fn export_retries_original_rows() {
    let values = vec![native_value(); 37];
    let export = || Graph::from_values(&values, 100);
    assert_eq!(
        refuse_row::<usize, _>(values.len(), export).unwrap_err(),
        ExportError::StorageUnavailable
    );
    assert_eq!(
        refuse_row::<SelectedPolynomialRootDefinition, _>(1, export).unwrap_err(),
        ExportError::StorageUnavailable
    );
    let graph = export().unwrap();
    assert_eq!(graph.roots, vec![graph.nodes.len() - 1; values.len()]);
    let limit = graph.nodes.len() - 1;
    assert_eq!(
        Graph::from_values(&values, limit).unwrap_err(),
        ExportError::NodeLimit(SelectedPolynomialNodeLimit { limit })
    );
    let graph = Graph::from_values(&values, limit + 1).unwrap();
    let policy = Context::strict();
    let replay = support::decided(graph.replay(limit + 1, &policy).unwrap());
    assert_eq!(replay.len(), values.len());
    check_cube_root(&replay[0], &policy);
    assert!(
        replay
            .iter()
            .all(|v| v.field().shares_authority(replay[0].field()))
    );
}

/// Refuse every allocation of a completed export with a native axis, a polynomial
/// extension and repeated outputs. This includes stack growth, the identity map,
/// coefficient indices, the four radical components and the final root row.
#[test]
fn every_export_allocation_is_retryable() {
    let x = native_value();
    let field = x.field();
    let row = ints(&[-2, 0, 0, 1])
        .into_iter()
        .map(|n| field.constant(n).unwrap())
        .collect();
    let policy = Context::strict();
    let extension = support::decided(field.select(row, 1.into(), 2.into(), &policy).unwrap());
    let y = extension.generator().unwrap();
    let values = [x.clone(), y.clone(), x, y];
    let export = || Graph::from_values(&values, 1000);
    REFUSAL.set(Some((0, usize::MAX)));
    let graph = export().unwrap();
    let requests = usize::MAX - REFUSAL.take().unwrap().1;
    assert!(requests > graph.nodes.len());
    for skip in 0..requests {
        REFUSAL.set(Some((0, skip)));
        let outcome = export();
        let pending = REFUSAL.take();
        assert_eq!(pending, None, "allocation {skip}");
        assert_eq!(
            outcome.unwrap_err(),
            ExportError::StorageUnavailable,
            "allocation {skip}"
        );
    }
    let retry = Graph::from_values(&values, graph.nodes.len()).unwrap();
    assert_eq!(retry.roots, graph.roots);
    assert_ne!(retry.roots[0], retry.roots[1]);
    assert_eq!(retry.roots[..2], retry.roots[2..]);
    for value in support::decided(retry.replay(graph.nodes.len(), &policy).unwrap()) {
        check_cube_root(&value, &policy);
    }
}

/// A repeated output needs one index per occurrence and no equally wide stack of handles.
/// The zero-record limit must reject the first distinct node before reserving any workspace.
#[test]
fn output_multiplicity_is_independent_of_record_limit() {
    let values = vec![native_value(); 4096];
    let empty = Graph::from_values(&[], 0).unwrap();
    assert!(empty.nodes.is_empty() && empty.roots.is_empty());
    SIZE_LIMIT.set(Some(1));
    let refused = Graph::from_values(&values, 0);
    SIZE_LIMIT.set(None);
    assert_eq!(
        refused.unwrap_err(),
        ExportError::NodeLimit(SelectedPolynomialNodeLimit { limit: 0 })
    );
    let single = Graph::from_values(&values[..1], 100).unwrap();
    SIZE_LIMIT.set(Some(values.len() * size_of::<usize>() + 1));
    let graph = Graph::from_values(&values, single.nodes.len());
    SIZE_LIMIT.set(None);
    let graph = graph.unwrap();
    assert_eq!(graph.nodes.len(), single.nodes.len());
    assert_eq!(graph.roots, vec![single.roots[0]; values.len()]);
}

/// Check the native equation copy, radicand and value tensors under both policies.
/// Extra trailing zeros in the stored layouts leave the selected number unchanged.
#[test]
fn native_replay_retries_payloads() {
    let mut graph = Graph::from_values(&[native_value()], 100).unwrap();
    let Node::NativeBase {
        first_speed_squared,
        ..
    } = &mut graph.nodes[0]
    else {
        panic!("first record must supply the native field")
    };
    let mut unit = vec![Real::zero(); 17];
    unit[0] = Real::one();
    *first_speed_squared = support::tensor(&[17], unit);
    let expression = graph
        .nodes
        .iter_mut()
        .find_map(|node| match node {
            Node::NativeBaseValue { expression, .. } => Some(expression),
            _ => None,
        })
        .unwrap();
    expression.product = support::tensor(&[23], vec![Real::zero(); 23]);
    for mode in [support::Mode::Strict, support::Mode::Approximate] {
        let policy = Context::new(mode, support::Authority::Defer, false);
        let replay = || graph.replay(graph.nodes.len(), &policy).unwrap();
        for len in [4, 17, 23] {
            let failed = refuse_row::<Real, _>(len, replay);
            assert_eq!(
                support::uncertain(failed),
                UncertaintyReason::StorageUnavailable
            );
            let values = support::decided(replay());
            assert_eq!(values.len(), 1);
            check_cube_root(&values[0], &policy);
            assert_eq!(policy.policy.observed.get(), 0);
        }
    }
}
