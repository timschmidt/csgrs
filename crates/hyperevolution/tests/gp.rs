//! Check tree construction, validation order and evaluation independently of call depth.

use std::collections::HashMap;

use hyperevolution::{
    GpBinaryOp, GpNode, GpRealExpr as Expr, GpValidationIssue as Issue,
    GpValidationLimits as Limits, GpValidationReport, Real, eval_gp_batch,
};
use proptest::prelude::*;

/// Build a small exact constant without introducing a floating-point conversion.
fn integer(n: i32) -> Expr {
    Expr::constant(Real::from(n))
}

/// Check that even the deep rejected tree can be inspected, evaluated independently,
/// cloned, compared, formatted and destroyed on a small native stack.
fn deep_trees() {
    let levels = 32_768;
    let tiny = Limits {
        input_arity: 1,
        max_depth: 1,
        max_nodes: 1,
    };
    let mut unary = Expr::input(0);
    let mut zero = integer(0);
    for _ in 0..levels {
        unary = -unary;
        zero = -zero;
    }
    assert_eq!(unary.depth(), levels + 1);
    assert_eq!(unary.node_count(), levels + 1);
    assert_eq!(
        unary.validate(tiny),
        GpValidationReport {
            depth: levels + 1,
            nodes: levels + 1,
            issues: vec![
                Issue::DepthExceeded {
                    depth: levels + 1,
                    max_depth: 1
                },
                Issue::NodeBudgetExceeded {
                    nodes: levels + 1,
                    max_nodes: 1
                },
            ]
        }
    );
    assert_eq!(unary, unary.clone());
    assert!(format!("{unary:?}").contains("Input"));
    assert_eq!(unary.eval(&[Real::one()]), Ok(Real::one()));
    let quotient = Expr::input(0) / zero;
    assert_eq!(quotient.validate(tiny).issues[2..], [Issue::DivisionByZero]);
    let mut left = integer(0);
    let mut right = integer(0);
    for _ in 0..levels {
        left = left - integer(1);
        right = integer(1) - right;
    }
    for expr in [&left, &right] {
        assert_eq!(expr.node_count(), levels * 2 + 1);
        assert_eq!(expr.depth(), levels + 1);
        assert_eq!(expr.validate(tiny).issues.len(), 2);
    }
    assert_eq!(
        eval_gp_batch(
            &[unary, quotient, left, right],
            &HashMap::from([(0, Real::one())])
        ),
        [
            Ok(Real::one()),
            Err(Issue::DivisionByZero),
            Ok(Real::from(-32_768)),
            Ok(Real::zero())
        ]
    );
}

/// Reproduce the former overflow in a thread with 256 KiB of stack.
#[cfg(not(target_family = "wasm"))]
#[test]
fn deep_native_expression_lifetime() {
    std::thread::Builder::new()
        .stack_size(256 * 1024)
        .spawn(deep_trees)
        .unwrap()
        .join()
        .unwrap();
}

/// WASI executes the same cases on the module's stack without spawning a thread.
#[cfg(target_family = "wasm")]
#[test]
fn deep_wasm_expression_lifetime() {
    deep_trees();
}

/// Validate the divisor at each division before visiting its children.
/// Failed inner division does not prove that its enclosing divisor is zero.
#[test]
fn relative_offsets_and_diagnostic_order_survive_both_join_directions() {
    let first = (Expr::input(4) + integer(2)) / (integer(3) - integer(3));
    let second = Expr::input(5) / (integer(1) / integer(0));
    let tree = -((first * second) + Expr::input(6));
    let divisions: Vec<_> = tree
        .nodes()
        .enumerate()
        .filter_map(|(index, node)| {
            if let GpNode::Binary {
                operator: GpBinaryOp::Div,
                right_offset,
            } = node
            {
                Some((index, index + right_offset))
            } else {
                None
            }
        })
        .collect();
    assert_eq!(divisions, [(3, 7), (10, 12), (12, 14)]);
    assert_eq!(tree.nodes().count(), 16);
    let issues = tree
        .validate(Limits {
            input_arity: 2,
            max_nodes: 16,
            max_depth: 6,
        })
        .issues;
    assert_eq!(
        issues,
        [
            Issue::DivisionByZero,
            Issue::InputOutOfBounds { input: 4, arity: 2 },
            Issue::InputOutOfBounds { input: 5, arity: 2 },
            Issue::DivisionByZero,
            Issue::InputOutOfBounds { input: 6, arity: 2 },
        ]
    );
    assert_eq!(tree.eval(&[]), Err(Issue::MissingInput { input: 4 }));
    assert_eq!(tree.eval(&vec![Real::one(); 5]), Err(Issue::DivisionByZero));
}

/// A constant divisor ends at its own last leaf. A missing slot in the
/// following sibling cannot suppress the zero issue or preempt evaluation.
#[test]
fn divisor_fold_stops_before_an_unrelated_sibling() {
    let tree = (integer(1) / -(integer(2) - integer(2))) + Expr::input(8);
    assert_eq!(
        tree.validate(Limits {
            input_arity: 9,
            max_nodes: 8,
            max_depth: 5
        })
        .issues,
        [Issue::DivisionByZero]
    );
    assert_eq!(tree.eval(&[]), Err(Issue::DivisionByZero));
}

proptest! {
    /// Compare mixed left and right extensions against bounded integer arithmetic.
    /// Consecutive division steps divide a known multiple by the original factor.
    #[test]
    fn mixed_extensions_preserve_values_and_sizes(
        steps in prop::collection::vec((0..6u8, 1..4i32), 1..24),
    ) {
        let mut tree = Expr::input(0);
        let mut expected = 7_i64;
        let (mut depth, mut nodes) = (1, 1);
        for (op, n) in steps {
            let k = i64::from(n);
            let (next, value, extra_depth, extra_nodes) = match op {
                0 => (tree + integer(n), expected + k, 1, 2),
                1 => (integer(n) - tree, k - expected, 1, 2),
                2 => (tree * integer(n), expected * k, 1, 2),
                3 => (-tree, -expected, 1, 1),
                4 => ((tree * integer(n)) / integer(n), expected, 2, 4),
                _ => (tree - integer(n), expected - k, 1, 2),
            };
            (tree, expected) = (next, value);
            depth += extra_depth;
            nodes += extra_nodes;
        }
        let report = tree.validate(Limits { input_arity: 1, max_depth: depth, max_nodes: nodes });
        prop_assert!(report.is_valid());
        prop_assert_eq!((report.depth, report.nodes), (depth, nodes));
        prop_assert_eq!(tree.eval(&[Real::from(7)]), Ok(Real::from(expected)));
    }
}

/// A missing right operand and an inner division failure both leave pending
/// outer operations. Neither may consume the next expression's first leaf.
#[test]
fn batch_recovers_after_partial_evaluations() {
    let trees = [
        integer(9) + (integer(4) * Expr::input(99)),
        Expr::input(3),
        integer(8) - (integer(1) / integer(0)),
        integer(15) / Expr::input(3),
    ];
    let results = eval_gp_batch(&trees, &HashMap::from([(3, Real::from(5))]));
    assert_eq!(
        results,
        [
            Err(Issue::MissingInput { input: 99 }),
            Ok(Real::from(5)),
            Err(Issue::DivisionByZero),
            Ok(Real::from(3)),
        ]
    );
}
