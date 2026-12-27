//! Regression witnesses for retained join origins, shared fields and exact replay.

#[path = "support/recursive_quadratic.rs"]
#[allow(dead_code)]
/// Native radical fixtures and policy accounting for join construction.
mod support;
use hypersolve::classification::Classification;
use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
use hypersolve::selected_polynomial_field::*;
use support::*;
/// Extract a decided classification, failing the witness on uncertainty.
fn value<T>(v: Classification<T>) -> T {
    match v {
        Classification::Decided(v) => v,
        _ => panic!("exact"),
    }
}
/// Independently select the real cube root of the integer in (1, 2).
fn root(n: i64) -> SelectedPolynomialField {
    let field = SelectedPolynomialField::from_recursive(
        support::decided(RecursiveQuadraticField::base(
            vec![],
            constant_tensor(0, real(1)),
            constant_tensor(0, real(1)),
        ))
        .unwrap(),
    );
    let coeff = [(-n), 0, 0, 1]
        .into_iter()
        .map(|x| field.constant(real(x)).unwrap())
        .collect();
    value(
        field
            .select(coeff, real(1), real(2), &TestContext::strict())
            .unwrap(),
    )
}
/// Count polynomial extensions from this field to its native base.
fn depth(field: &SelectedPolynomialField) -> usize {
    let mut f = field;
    let mut n = 0;
    while let Some(p) = f.parent() {
        n += 1;
        f = p;
    }
    n
}
/// Join three independent cubic selections, then reuse their retained common ancestor.
#[test]
fn a_native_base_already_containing_all_sources_keeps_polynomial_ancestry() {
    let a = root(2);
    let b = root(3);
    let c = root(2);
    let ab = value(a.joined_with(&b, &TestContext::strict()).unwrap());
    assert_eq!(depth(ab.field()), 2);
    let abc = value(ab.field().joined_with(&c, &TestContext::strict()).unwrap());
    assert_eq!(depth(abc.field()), 3);
    assert!(
        abc.field().parent().unwrap().shares_authority(ab.field()),
        "a native base with every required source must retain its already admitted polynomial ancestors"
    );
    let reused = value(
        abc.field()
            .joined_with(ab.field(), &TestContext::strict())
            .unwrap(),
    );
    assert_eq!(
        depth(reused.field()),
        3,
        "reconsuming the original shared operand must not append its generators again"
    );
    assert!(reused.field().shares_authority(abc.field()));
}

/// Embed a shared cubic axis from a smaller native base while keeping the original tower and
/// generator relation.
#[test]
fn a_contained_native_axis_retains_its_original_polynomial_tower() {
    use hyperreal::RealSign;
    use hypersolve::recursive_quadratic_field::recursive_quadratic_rational_value;
    let context = TestContext::strict();
    let native = |sources: Vec<_>| {
        let one = constant_tensor(sources.len(), real(1));
        support::decided(RecursiveQuadraticField::base(sources, one.clone(), one)).unwrap()
    };
    let first_native = native(vec![cube_root_two(), cube_root_three()]);
    let second_native = native(vec![cube_root_two()]);
    let first = SelectedPolynomialField::from_recursive(first_native.clone());
    let second = SelectedPolynomialField::from_recursive(second_native.clone());
    let a = first
        .import_recursive(
            &recursive_quadratic_rational_value(
                &base_arc(&first_native),
                hypersolve::DenseTensorPolynomial::from_axis_polynomial(2, 0, &[real(0), real(1)])
                    .unwrap(),
            )
            .unwrap(),
        )
        .unwrap();
    let b = second
        .import_recursive(
            &recursive_quadratic_rational_value(
                &base_arc(&second_native),
                axis_tensor(&[real(0), real(1)]),
            )
            .unwrap(),
        )
        .unwrap();
    let selected = value(
        first
            .select(
                vec![
                    a.scale(&real(-1)).unwrap(),
                    first.constant(real(0)).unwrap(),
                    first.constant(real(0)).unwrap(),
                    first.constant(real(1)).unwrap(),
                ],
                real(1),
                real(2),
                &context,
            )
            .unwrap(),
    );
    let joined = value(selected.joined_with(&second, &context).unwrap());
    assert!(joined.field().shares_authority(&selected));
    assert_eq!(
        joined
            .embed(&a)
            .unwrap()
            .subtract(&joined.embed(&b).unwrap())
            .unwrap()
            .sign(&context)
            .unwrap(),
        Classification::Decided(RealSign::Zero)
    );
    let g = joined.embed(&selected.generator().unwrap()).unwrap();
    assert_eq!(
        g.multiply(&g)
            .unwrap()
            .multiply(&g)
            .unwrap()
            .subtract(&joined.embed(&b).unwrap())
            .unwrap()
            .sign(&context)
            .unwrap(),
        Classification::Decided(RealSign::Zero)
    );
    let replay = SelectedPolynomialDefinition::from_values(&[g], 1000).unwrap();
    assert_eq!(value(replay.replay(1000, &context).unwrap()).len(), 1);
}

/// Recover the second generator under a repeated join without increasing tower depth.
#[test]
fn consuming_the_original_second_operand_keeps_its_certified_generator() {
    let context = TestContext::strict();
    let a = root(2);
    let b = root(3);
    let ab = value(a.joined_with(&b, &context).unwrap());
    assert_eq!(depth(ab.field()), 2);
    let again = value(ab.field().joined_with(&b, &context).unwrap());
    let image = again.embed(&b.generator().unwrap()).unwrap();
    assert_eq!(
        image
            .multiply(&image)
            .unwrap()
            .multiply(&image)
            .unwrap()
            .subtract(&again.field().constant(real(3)).unwrap())
            .unwrap()
            .sign(&context)
            .unwrap(),
        Classification::Decided(hyperreal::RealSign::Zero)
    );
    assert_eq!(
        depth(again.field()),
        2,
        "a validated original generator correspondence must survive later joins"
    );
}

#[path = "support/selected_polynomial_replay.rs"]
/// Test wire format shared by the graph producer and fresh receiver.
mod codec;

/// Require the strict cube residual to vanish against an independently supplied integer.
fn cube_is(value: &SelectedPolynomialValue, expected: i64) {
    assert_eq!(
        value
            .multiply(value)
            .unwrap()
            .multiply(value)
            .unwrap()
            .subtract(&value.field().constant(real(expected)).unwrap())
            .unwrap()
            .sign(&TestContext::strict())
            .unwrap(),
        Classification::Decided(hyperreal::RealSign::Zero)
    );
}

/// Reconsume each original operand under both policies with zero promotion allowance.
#[test]
fn repeated_joins_reuse_both_original_operands_without_promotion() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    for context in [
        TestContext::strict(),
        TestContext::approximate(),
        TestContext::strict(),
    ] {
        let a = root(2);
        let b = root(3);
        let ab = value(a.joined_with(&b, &context).unwrap());
        let original = ab.field().clone();
        let mut current = original.clone();
        for _ in 0..8 {
            for source in [&a, &b] {
                let reused = with_budget(
                    WorkBudget {
                        refinements: 4096,
                        promotions: 0,
                    },
                    || current.joined_with(source, &context).unwrap(),
                );
                let join = value(reused.result.unwrap());
                assert_eq!(reused.usage.promotions, 0);
                assert_eq!(depth(join.field()), 2);
                assert!(join.field().shares_authority(&original));
                cube_is(&join.embed(&a.generator().unwrap()).unwrap(), 2);
                // Each join only promises embeddings of its own operands;
                // the original second source is consumed on its own turn.
                if source.shares_authority(&b) {
                    cube_is(&join.embed(&b.generator().unwrap()).unwrap(), 3);
                }
                current = join.field().clone();
            }
        }
        assert_eq!(context.approximations(), 0);
    }
}

/// Rejoin overlapping towers without duplicate generators and preserve a newly selected equal
/// root as independent.
#[test]
fn diamond_joins_share_transported_generators_and_keep_independent_selections() {
    let context = TestContext::strict();
    let a = root(2);
    let b = root(3);
    let c = root(5);
    let ab = value(a.joined_with(&b, &context).unwrap());
    let ac = value(a.joined_with(&c, &context).unwrap());
    let bc = value(b.joined_with(&c, &context).unwrap());
    let abc = value(ab.field().joined_with(ac.field(), &context).unwrap());
    assert_eq!(depth(abc.field()), 3);
    let reunited = value(abc.field().joined_with(bc.field(), &context).unwrap());
    assert_eq!(depth(reunited.field()), 3);
    assert!(reunited.field().shares_authority(abc.field()));
    cube_is(
        &reunited
            .embed(&bc.embed(&b.generator().unwrap()).unwrap())
            .unwrap(),
        3,
    );
    cube_is(
        &reunited
            .embed(&bc.embed(&c.generator().unwrap()).unwrap())
            .unwrap(),
        5,
    );
    // A newly selected equal root has its own selection authority. It cannot
    // acquire an origin link merely from the same polynomial or interval.
    let independent_b = root(3);
    let independent = value(abc.field().joined_with(&independent_b, &context).unwrap());
    assert_eq!(depth(independent.field()), 4);
    cube_is(
        &independent
            .embed(&independent_b.generator().unwrap())
            .unwrap(),
        3,
    );
}

/// Encode both joined images followed by the two original cube roots of two and three.
fn join_graph() -> SelectedPolynomialDefinition {
    let a = root(2);
    let b = root(3);
    let join = value(a.joined_with(&b, &TestContext::strict()).unwrap());
    let outputs = [
        join.embed(&a.generator().unwrap()).unwrap(),
        join.embed(&b.generator().unwrap()).unwrap(),
        a.generator().unwrap(),
        b.generator().unwrap(),
    ];
    SelectedPolynomialDefinition::from_values(&outputs, 10000).unwrap()
}

/// Run the named libtest against the encoded graph, remove the fixture and
/// require one completed receiver record. A successful zero-test filter produces none.
fn replay_in_child(case: &str, input: &str, wire: &str, receipt: &str) {
    let path = std::env::temp_dir().join(format!(
        "hypersolve-{case}-{}-{}.json",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::write(&path, wire).unwrap();
    let child = std::process::Command::new(replay_binary::path().unwrap())
        .args(["--exact", case, "--nocapture"])
        .env(input, &path)
        .output();
    std::fs::remove_file(path).unwrap();
    let child = child.unwrap();
    let stdout = String::from_utf8(child.stdout).unwrap();
    assert!(
        child.status.success(),
        "{stdout}{}",
        String::from_utf8_lossy(&child.stderr)
    );
    assert_eq!(
        replay_record::unique(&stdout, case, "JOIN_REPLAY "),
        Some(receipt)
    );
}

/// Both images must reference the same join and the last two values must
/// reference its two original field records in operand order.
fn has_original_join_operands(graph: &SelectedPolynomialDefinition) -> bool {
    use SelectedPolynomialDefinitionNode as Node;
    let field = |index: usize| match graph.nodes.get(index) {
        Some(Node::PolynomialValue { field, .. }) => Some(*field),
        _ => None,
    };
    let &[left, right, original_left, original_right] = graph.roots.as_slice() else {
        return false;
    };
    let Some(join) = field(left) else {
        return false;
    };
    matches!(graph.nodes.get(join), Some(Node::JoinedField { first, second })
        if field(right) == Some(join) && first != second
            && field(original_left) == Some(*first) && field(original_right) == Some(*second))
}

/// Check that cold reconstruction preserves both shared images and distinct operand authorities.
fn assert_join_fields(values: &[SelectedPolynomialValue]) {
    let [left, right, first, second] = values else {
        panic!("four join outputs")
    };
    assert!(left.field().shares_authority(right.field()));
    assert!(
        left.field()
            .parent()
            .unwrap()
            .shares_authority(first.field())
    );
    assert!(!first.field().shares_authority(second.field()));
    assert_eq!(depth(second.field()), 1);
}

/// Substituting a joined image or exchanging equal source roots preserves scalar values
/// while losing the requested output provenance.
#[test]
fn join_output_provenance_distinguishes_equal_source_values() {
    let graph = equal_generator_graph();
    assert!(has_original_join_operands(&graph));
    for roots in [
        [
            graph.roots[0],
            graph.roots[1],
            graph.roots[2],
            graph.roots[1],
        ],
        [
            graph.roots[0],
            graph.roots[1],
            graph.roots[3],
            graph.roots[2],
        ],
    ] {
        let mut changed = graph.clone();
        changed.roots = roots.to_vec();
        for value in value(changed.replay(10000, &TestContext::strict()).unwrap()) {
            cube_is(&value, 2);
        }
        assert!(!has_original_join_operands(&changed));
    }
}

/// Check output fields and cubics, then reconsume each original and compare it with its
/// corresponding image.
fn verify_replayed_join(graph: &SelectedPolynomialDefinition) -> Vec<SelectedPolynomialValue> {
    let context = TestContext::strict();
    let values = value(graph.replay(graph.nodes.len(), &context).unwrap());
    assert!(has_original_join_operands(graph));
    assert_join_fields(&values);
    for (v, expected) in values.iter().zip([2, 3, 2, 3]) {
        cube_is(v, expected);
    }
    let mut field = values[0].field().clone();
    for (original, image) in values[2..].iter().zip(&values[..2]) {
        let joined = value(field.joined_with(original.field(), &context).unwrap());
        assert_eq!(depth(joined.field()), 2);
        assert_eq!(
            joined
                .embed(original)
                .unwrap()
                .subtract(&joined.embed(image).unwrap())
                .unwrap()
                .sign(&context)
                .unwrap(),
            Classification::Decided(hyperreal::RealSign::Zero)
        );
        field = joined.field().clone();
    }
    values
}

/// Reconstruct a join in a fresh receiver, rejoin both sources, and repeat after deterministic
/// re-encoding.
#[test]
fn join_correspondences_survive_fresh_process_replay_and_further_joins() {
    /// Location of the graph supplied to the fresh receiver.
    const INPUT: &str = "HYPERSOLVE_JOIN_CORRESPONDENCE_INPUT";
    /// Emitted after both generations of this fixture pass all relation checks.
    const RECEIPT: &str = "JOIN_REPLAY distinct generators";
    if let Some(path) = std::env::var_os(INPUT) {
        let graph = codec::decode(&std::fs::read_to_string(path).unwrap());
        let values = verify_replayed_join(&graph);
        let next = SelectedPolynomialDefinition::from_values(&values, 10000).unwrap();
        assert_eq!(codec::encode(&next), codec::encode(&graph));
        verify_replayed_join(&next);
        println!("{RECEIPT}");
        return;
    }
    let graph = join_graph();
    assert!(
        graph
            .nodes
            .iter()
            .any(|node| matches!(node, SelectedPolynomialDefinitionNode::JoinedField { .. }))
    );
    let wire = codec::encode(&graph);
    assert_eq!(wire, codec::encode(&codec::decode(&wire)));
    replay_in_child(
        "join_correspondences_survive_fresh_process_replay_and_further_joins",
        INPUT,
        &wire,
        RECEIPT,
    );
}

/// Reject invalid join edges and selectors and distinguish graph-size refusal from a retryable
/// promotion limit.
#[test]
fn join_recipes_validate_original_selectors_references_and_resource_retries() {
    use SelectedPolynomialDefinitionNode as Node;
    use SelectedPolynomialReplayError as ReplayError;
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let graph = join_graph();
    let joined_index = graph
        .nodes
        .iter()
        .position(|node| matches!(node, Node::JoinedField { .. }))
        .unwrap();
    let wrong_kind = graph.nodes[..joined_index]
        .iter()
        .position(|node| {
            matches!(
                node,
                Node::NativeValue { .. } | Node::PolynomialValue { .. }
            )
        })
        .unwrap();
    for reference in [joined_index, usize::MAX, wrong_kind] {
        let mut bad = graph.clone();
        if let Node::JoinedField { second, .. } = &mut bad.nodes[joined_index] {
            *second = reference;
        }
        assert!(matches!(
            bad.replay(10000, &TestContext::strict()),
            Err(ReplayError::InvalidReference { .. })
        ));
    }
    let mut bad = graph.clone();
    bad.nodes.push(Node::JoinedField {
        first: graph.roots[0],
        second: usize::MAX,
    });
    assert!(matches!(
        bad.replay(10000, &TestContext::strict()),
        Err(ReplayError::InvalidReference { .. })
    ));
    let mut bad = graph.clone();
    let original = match bad.nodes[joined_index] {
        Node::JoinedField { second, .. } => second,
        _ => unreachable!(),
    };
    if let Node::PolynomialField { lower, upper, .. } = &mut bad.nodes[original] {
        *lower = real(3);
        *upper = real(4);
    } else {
        panic!("original selected source")
    }
    assert!(matches!(
        bad.replay(10000, &TestContext::strict()),
        Err(ReplayError::Field(SelectedPolynomialError::NoRoot))
    ));
    assert!(matches!(
        graph.replay(graph.nodes.len() - 1, &TestContext::strict()),
        Err(ReplayError::NodeLimit(_))
    ));
    let refused = with_budget(WorkBudget::ZERO, || {
        let result = graph
            .replay(graph.nodes.len(), &TestContext::strict())
            .unwrap();
        assert!(matches!(
            result,
            Classification::Uncertain(
                hypersolve::classification::UncertaintyReason::BudgetExhausted
            )
        ));
        result
    });
    assert_eq!(
        refused.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    for _ in 0..2 {
        let retry = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 64,
            },
            || verify_replayed_join(&graph),
        );
        assert_eq!(retry.result.unwrap().len(), 4);
    }
}

/// Build a join whose two cubic generators depend on disjoint selected native axes.
/// Reuse the second operand before exporting both generator images and their coefficients.
fn foreign_join_graph() -> SelectedPolynomialDefinition {
    let context = TestContext::strict();
    let first_native = support::decided(RecursiveQuadraticField::base(
        vec![cube_root_two()],
        constant_tensor(1, real(1)),
        constant_tensor(1, real(1)),
    ))
    .unwrap();
    let a_native = value(first_native.retained_root_value(&cube_root_two())).unwrap();
    let first = SelectedPolynomialField::from_recursive(first_native);
    let a = first.import_recursive(&a_native).unwrap();
    let root_over = |value: &SelectedPolynomialValue| {
        let parent = value.field();
        value_from_selection(
            parent,
            vec![
                value.scale(&real(-1)).unwrap(),
                parent.constant(real(0)).unwrap(),
                parent.constant(real(0)).unwrap(),
                parent.constant(real(1)).unwrap(),
            ],
            &context,
        )
    };
    let first_root = root_over(&a);
    let second_base = support::decided(RecursiveQuadraticField::base(
        vec![sqrt_two_root()],
        constant_tensor(1, real(2)),
        constant_tensor(1, real(3)),
    ))
    .unwrap();
    let s = value(second_base.retained_root_value(&sqrt_two_root())).unwrap();
    let radicand = s.add(&second_base.constant(real(1)).unwrap()).unwrap();
    let second_native = second_base.extension(radicand.clone()).unwrap();
    let radical = second_native
        .retained_positive_square_root(&radicand)
        .unwrap();
    let second = SelectedPolynomialField::from_recursive(second_native);
    let radical = second.import_recursive(&radical).unwrap();
    let second_root = root_over(&radical);
    let joined = value(first_root.joined_with(&second_root, &context).unwrap());
    let reused = value(joined.field().joined_with(&second_root, &context).unwrap());
    assert_eq!(depth(reused.field()), depth(joined.field()));
    let x = reused.embed(&second_root.generator().unwrap()).unwrap();
    let r = reused.embed(&radical).unwrap();
    assert_eq!(
        x.multiply(&x)
            .unwrap()
            .multiply(&x)
            .unwrap()
            .subtract(&r)
            .unwrap()
            .sign(&context)
            .unwrap(),
        Classification::Decided(hyperreal::RealSign::Zero)
    );
    let outputs = [
        joined.embed(&first_root.generator().unwrap()).unwrap(),
        x,
        first_root.generator().unwrap(),
        second_root.generator().unwrap(),
        joined.embed(&a).unwrap(),
        r,
        reused.embed(&second.import_recursive(&s).unwrap()).unwrap(),
    ];
    SelectedPolynomialDefinition::from_values(&outputs, 10000).unwrap()
}

/// Recover both native axes and the selected positive radical in a fresh process.
/// Rejoining each original cubic must recover its exported image at the same tower depth.
#[test]
fn foreign_native_coefficient_maps_survive_generator_reuse_and_replay() {
    /// Encoded graph supplied by the parent to a native or WASI receiver.
    const INPUT: &str = "HYPERSOLVE_FOREIGN_JOIN_REPLAY_INPUT";
    /// Completion record emitted only after checking every reconstructed relation.
    const RECEIPT: &str = "JOIN_REPLAY foreign native coefficients";
    let Some(path) = std::env::var_os(INPUT) else {
        replay_in_child(
            "foreign_native_coefficient_maps_survive_generator_reuse_and_replay",
            INPUT,
            &codec::encode(&foreign_join_graph()),
            RECEIPT,
        );
        return;
    };
    let context = TestContext::strict();
    let graph = codec::decode(&std::fs::read_to_string(path).unwrap());
    let values = value(graph.replay(graph.nodes.len(), &context).unwrap());
    let [left, right, first, second, a, r, s] = values.as_slice() else {
        panic!("expected both cubic images, their original generators and three coefficients");
    };
    let field = left.field();
    assert_eq!(depth(field), 2);
    assert!(!first.field().shares_authority(second.field()));
    for scalar in [left, right, a, r, s] {
        assert!(field.shares_authority(scalar.field()));
        assert_eq!(
            scalar.sign(&context).unwrap(),
            Classification::Decided(hyperreal::RealSign::Positive)
        );
    }
    let equal = |lhs: &SelectedPolynomialValue, rhs: &SelectedPolynomialValue| {
        assert_eq!(
            lhs.subtract(rhs).unwrap().sign(&context).unwrap(),
            Classification::Decided(hyperreal::RealSign::Zero)
        );
    };
    cube_is(a, 2);
    equal(&s.multiply(s).unwrap(), &field.constant(real(2)).unwrap());
    equal(
        &r.multiply(r).unwrap(),
        &s.add(&field.constant(real(1)).unwrap()).unwrap(),
    );
    for (original, image, coefficient) in [(first, left, a), (second, right, r)] {
        equal(
            &image.multiply(image).unwrap().multiply(image).unwrap(),
            coefficient,
        );
        let again = value(field.joined_with(original.field(), &context).unwrap());
        assert_eq!(depth(again.field()), depth(field));
        equal(
            &again.embed(original).unwrap(),
            &again.embed(image).unwrap(),
        );
    }
    assert_eq!(context.approximations(), 0);
    println!("{RECEIPT}");
}

/// Require one strict root in the open interval (1, 2) over the supplied parent.
fn value_from_selection(
    parent: &SelectedPolynomialField,
    coefficients: Vec<SelectedPolynomialValue>,
    context: &TestContext,
) -> SelectedPolynomialField {
    value(
        parent
            .select(coefficients, real(1), real(2), context)
            .unwrap(),
    )
}

/// Inject negative divisors into both representations and verify the resulting signed values
/// after replay.
#[test]
fn replay_preserves_valid_negative_native_and_polynomial_denominators() {
    use SelectedPolynomialDefinitionNode as Node;
    let context = TestContext::strict();
    let field = root(2);
    let native = field.parent().unwrap();
    let outputs = [
        // Emit the denominator first: replay requires every dependency to
        // precede its consumer, including deliberately negative ratios.
        native.constant(real(-1)).unwrap(),
        native.constant(real(2)).unwrap(),
        field.generator().unwrap(),
        native.constant(real(0)).unwrap(),
    ];
    let mut graph = SelectedPolynomialDefinition::from_values(&outputs, 10000).unwrap();
    let negative = graph.roots[0];
    let negative_numerator = match graph.nodes[negative] {
        Node::NativeValue { numerator, .. } => numerator,
        _ => panic!("native negative one"),
    };
    for output in [1, 3] {
        if let Node::NativeValue { denominator, .. } = &mut graph.nodes[graph.roots[output]] {
            *denominator = negative_numerator;
        } else {
            panic!("native ratio")
        }
    }
    if let Node::PolynomialValue { denominator, .. } = &mut graph.nodes[graph.roots[2]] {
        *denominator = vec![negative];
    } else {
        panic!("polynomial ratio")
    }
    let replayed = value(graph.replay(graph.nodes.len(), &context).unwrap());
    for (index, expected) in [(0, -1), (1, -2), (3, 0)] {
        assert_eq!(
            replayed[index]
                .subtract(&replayed[index].field().constant(real(expected)).unwrap())
                .unwrap()
                .sign(&context)
                .unwrap(),
            Classification::Decided(hyperreal::RealSign::Zero)
        );
    }
    cube_is(&replayed[2], -2);
    let normalized = SelectedPolynomialDefinition::from_values(&replayed, 10000).unwrap();
    let again = value(normalized.replay(normalized.nodes.len(), &context).unwrap());
    cube_is(&again[2], -2);
}

/// Retain at most the fixture’s byte limit, signalling a formatting error on overflow.
struct BoundedDebug {
    /// Accepted UTF-8 diagnostic text, limited before each append.
    text: String,
    /// Largest accepted byte count for one rendering.
    limit: usize,
}
impl std::fmt::Write for BoundedDebug {
    /// Reject the first chunk that would exceed the byte limit without retaining it.
    fn write_str(&mut self, text: &str) -> std::fmt::Result {
        if text.len() > self.limit - self.text.len() {
            Err(std::fmt::Error)
        } else {
            self.text.push_str(text);
            Ok(())
        }
    }
}
/// Require formatting to finish within 2048 UTF-8 bytes before inspecting the reported shape.
fn bounded_diagnostic(value: &impl std::fmt::Debug) -> String {
    let mut writer = BoundedDebug {
        text: String::new(),
        limit: 2048,
    };
    std::fmt::write(&mut writer, format_args!("{value:?}"))
        .expect("diagnostic exceeded 2048 bytes");
    writer.text
}
/// Bound diagnostic size at four tower depths while independently checking each square-root relation.
#[test]
fn shared_selected_field_and_value_diagnostics_are_shallow() {
    let context = TestContext::strict();
    let mut field = root(2);
    let base = field.parent().unwrap();
    assert!(bounded_diagnostic(base).contains("kind: \"recursive\""));
    let base_value = bounded_diagnostic(&base.constant(real(2)).unwrap());
    assert_eq!(base_value.matches("kind: \"recursive\"").count(), 2);
    let mut samples = Vec::new();
    for depth in 0..=3 {
        let generator = field.generator().unwrap();
        let field_text = bounded_diagnostic(&field);
        let value_text = bounded_diagnostic(&generator);
        assert!(field_text.contains("kind: \"extension\""));
        // The base polynomial is cubic, and each dependent square root has a quadratic equation.
        let coefficient_count = if depth == 0 { 4 } else { 3 };
        assert!(field_text.contains(&format!("defining_coefficients: {coefficient_count}")));
        assert!(value_text.contains(&field_text));
        assert!(value_text.contains("numerator_terms: 2"));
        assert!(value_text.contains("denominator_terms: 1"));
        samples.push((depth, field_text.len(), value_text.len()));
        if depth != 3 {
            let coefficients = vec![
                generator.scale(&real(-1)).unwrap(),
                field.constant(real(0)).unwrap(),
                field.constant(real(1)).unwrap(),
            ];
            field = value(
                field
                    .select(coefficients, real(1), real(2), &context)
                    .unwrap(),
            );
            let next = field.generator().unwrap();
            assert_eq!(
                next.multiply(&next)
                    .unwrap()
                    .subtract(&field.lift(&generator).unwrap())
                    .unwrap()
                    .sign(&context)
                    .unwrap(),
                Classification::Decided(hyperreal::RealSign::Zero)
            );
        }
    }
    eprintln!("selected diagnostics (depth, field bytes, value bytes): {samples:?}");
}

/// Replay a divisor invertible only at the selected root, use its quotient in a new selection
/// and reject a zero divisor.
#[test]
fn joined_nonunit_quotient_replays_before_dependent_selection() {
    let context = TestContext::strict();
    let base = root(2).parent().unwrap().clone();
    // P=(x²-2)(x-3). At the selected sqrt(2), x-3 is nonzero;
    // at the other component x=3 it vanishes, so it has no global inverse.
    let relation = [6, -2, -3, 1];
    let first = value(
        base.select(
            relation
                .into_iter()
                .map(|x| base.constant(real(x)).unwrap())
                .collect(),
            real(1),
            (real(3) / real(2)).unwrap(),
            &context,
        )
        .unwrap(),
    );
    let second = root(3);
    let joined = value(first.joined_with(&second, &context).unwrap());
    let a = joined.embed(&first.generator().unwrap()).unwrap();
    let b = joined.embed(&second.generator().unwrap()).unwrap();
    let divisor = a
        .subtract(&joined.field().constant(real(3)).unwrap())
        .unwrap();
    assert_eq!(
        value(divisor.sign(&context).unwrap()),
        hyperreal::RealSign::Negative
    );
    let quotient = value(b.divide(&divisor, &context).unwrap());
    let zero_coefficient = joined.field().parent().unwrap().constant(real(0)).unwrap();
    // Place the correctly typed zero before the quotient so tampering tests
    // denominator validation, not a forward-reference or field-type rejection.
    let graph =
        SelectedPolynomialDefinition::from_values(&[zero_coefficient, quotient, a, b], 10000)
            .unwrap();
    let wire = codec::encode(&graph);
    let replayed = value(codec::decode(&wire).replay(10000, &context).unwrap());
    let [_, q, a, b] = replayed.as_slice() else {
        panic!("four values")
    };
    let d = a.subtract(&a.field().constant(real(3)).unwrap()).unwrap();
    assert_eq!(
        value(
            q.multiply(&d)
                .unwrap()
                .subtract(b)
                .unwrap()
                .sign(&context)
                .unwrap()
        ),
        hyperreal::RealSign::Zero
    );
    assert_eq!(
        value(
            a.multiply(a)
                .unwrap()
                .subtract(&a.field().constant(real(2)).unwrap())
                .unwrap()
                .sign(&context)
                .unwrap()
        ),
        hyperreal::RealSign::Zero
    );
    cube_is(b, 3);
    let dependent = value(
        q.field()
            .select(
                vec![
                    q.clone(),
                    q.field().constant(real(0)).unwrap(),
                    q.field().constant(real(1)).unwrap(),
                ],
                real(0),
                real(2),
                &context,
            )
            .unwrap(),
    );
    let z = dependent.generator().unwrap();
    assert_eq!(
        value(
            z.multiply(&z)
                .unwrap()
                .add(q)
                .unwrap()
                .sign(&context)
                .unwrap()
        ),
        hyperreal::RealSign::Zero
    );
    assert_eq!(
        value(z.sign(&context).unwrap()),
        hyperreal::RealSign::Positive
    );
    let mut field = Some(a.field());
    let mut retained = false;
    while let Some(next) = field {
        if let Some(coefficients) = next.defining_polynomial()
            && coefficients.len() == relation.len()
        {
            let original = coefficients
                .iter()
                .zip(relation)
                .all(|(coefficient, expected)| {
                    value(
                        coefficient
                            .subtract(&coefficient.field().constant(real(expected)).unwrap())
                            .unwrap()
                            .sign(&context)
                            .unwrap(),
                    ) == hyperreal::RealSign::Zero
                });
            retained |= original;
        }
        field = next.parent();
    }
    assert!(
        retained,
        "the original reducible relation remains authoritative"
    );
    let mut tampered = codec::decode(&wire);
    let zero = tampered.roots[0];
    let output = tampered.roots[1];
    let SelectedPolynomialDefinitionNode::PolynomialValue { denominator, .. } =
        &mut tampered.nodes[output]
    else {
        panic!("joined polynomial quotient")
    };
    *denominator = vec![zero];
    assert!(matches!(
        tampered.replay(10000, &context),
        Err(SelectedPolynomialReplayError::Field(
            SelectedPolynomialError::ZeroDenominator
        ))
    ));
    assert_eq!(context.approximations(), 0);
}

/// Encode two independently constructed equal roots together with their two joined images.
fn equal_generator_graph() -> SelectedPolynomialDefinition {
    let a = root(2);
    let b = root(2);
    assert!(!a.shares_authority(&b));
    let join = value(a.joined_with(&b, &TestContext::strict()).unwrap());
    SelectedPolynomialDefinition::from_values(
        &[
            join.embed(&a.generator().unwrap()).unwrap(),
            join.embed(&b.generator().unwrap()).unwrap(),
            a.generator().unwrap(),
            b.generator().unwrap(),
        ],
        10000,
    )
    .unwrap()
}

/// Check source identity, constant coordinates and zero-promotion reuse across policy transitions.
fn verify_equal_generator_graph(
    graph: &SelectedPolynomialDefinition,
) -> Vec<SelectedPolynomialValue> {
    use SelectedPolynomialDefinitionNode as Node;
    let values = value(graph.replay(10000, &TestContext::strict()).unwrap());
    assert!(has_original_join_operands(graph));
    assert_join_fields(&values);
    for v in &values {
        cube_is(v, 2);
    }
    assert!(!values[2].field().shares_authority(values[3].field()));
    let Node::PolynomialValue {
        numerator,
        denominator,
        ..
    } = &graph.nodes[graph.roots[1]]
    else {
        panic!("the transported original field remains recorded");
    };
    assert_eq!((numerator.len(), denominator.len()), (1, 1));
    for context in [
        TestContext::strict(),
        TestContext::approximate(),
        TestContext::strict(),
    ] {
        let reused =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
                let join = value(
                    values[0]
                        .field()
                        .joined_with(values[3].field(), &context)
                        .unwrap(),
                );
                assert_eq!(depth(join.field()), 2);
                cube_is(&join.embed(&values[3]).unwrap(), 2);
            });
        assert!(reused.result.is_ok());
        assert_eq!(reused.usage, hypersolve::work_budget::WorkUsage::default());
        assert_eq!(context.approximations(), 0);
    }
    values
}

/// Replay equal roots with distinct sources, verify a failed selector, and retry a refused join.
#[test]
fn equal_generator_reduction_replays_fresh_with_original_selections_and_retries() {
    /// Location of the graph supplied to the fresh receiver.
    const INPUT: &str = "HYPERSOLVE_EQUAL_GENERATOR_REPLAY_INPUT";
    /// Emitted after both generations of this fixture pass all relation checks.
    const RECEIPT: &str = "JOIN_REPLAY equal generators";
    if let Some(path) = std::env::var_os(INPUT) {
        let graph = codec::decode(&std::fs::read_to_string(path).unwrap());
        let values = verify_equal_generator_graph(&graph);
        let next = SelectedPolynomialDefinition::from_values(&values, 10000).unwrap();
        assert_eq!(codec::encode(&next), codec::encode(&graph));
        verify_equal_generator_graph(&next);
        println!("{RECEIPT}");
        return;
    }
    let a = root(2);
    let b = root(2);
    let denied =
        hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
            assert!(matches!(
                a.joined_with(&b, &TestContext::strict()).unwrap(),
                Classification::Uncertain(
                    hypersolve::classification::UncertaintyReason::BudgetExhausted
                )
            ));
        });
    assert!(denied.result.is_err());
    assert_eq!(denied.usage, hypersolve::work_budget::WorkUsage::default());
    let retry = hypersolve::work_budget::with_budget(
        hypersolve::work_budget::WorkBudget {
            refinements: 1000,
            promotions: 1,
        },
        || value(a.joined_with(&b, &TestContext::strict()).unwrap()),
    );
    assert_eq!(retry.usage.promotions, 1);
    let joined = retry.result.unwrap();
    cube_is(&joined.embed(&b.generator().unwrap()).unwrap(), 2);
    let graph = equal_generator_graph();
    verify_equal_generator_graph(&graph);
    let mut bad = graph.clone();
    let source = bad
        .nodes
        .iter()
        .find_map(|node| match node {
            SelectedPolynomialDefinitionNode::JoinedField { second, .. } => Some(*second),
            _ => None,
        })
        .unwrap();
    if let SelectedPolynomialDefinitionNode::PolynomialField { lower, upper, .. } =
        &mut bad.nodes[source]
    {
        *lower = real(3);
        *upper = real(4);
    } else {
        panic!("original independent selection");
    }
    assert!(matches!(
        bad.replay(10000, &TestContext::strict()),
        Err(SelectedPolynomialReplayError::Field(
            SelectedPolynomialError::NoRoot
        ))
    ));
    replay_in_child(
        "equal_generator_reduction_replays_fresh_with_original_selections_and_retries",
        INPUT,
        &codec::encode(&graph),
        RECEIPT,
    );
}

#[path = "support/replay_binary.rs"]
/// Locate the native libtest or its configured WASI replay driver.
mod replay_binary;

/// Extract a unique evidence record from the selected replay process.
#[path = "support/replay_record.rs"]
mod replay_record;
