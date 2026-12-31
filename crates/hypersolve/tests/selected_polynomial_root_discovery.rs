//! Isolate distinct roots over selected fields and reuse their original relations after replay.

#[path = "support/recursive_quadratic.rs"]
#[allow(dead_code)]
mod support;

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
use fixture_order::real_order;

use hyperreal::{Real, RealSign};
use hypersolve::recursive_quadratic_field::RecursiveQuadraticField;
use hypersolve::selected_polynomial_field::{SelectedPolynomialField, SelectedPolynomialValue};
use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
use support::selected::{coefficients, is_zero, power_by_squaring as power, select};
use support::*;

/// Selects a dependent cubic and replays its relation to its parent after conversion to a definition graph.
#[test]
fn selected_field_simple_root_discovery_control() {
    use hypersolve::OrderedFieldRootIsolationStatus;
    let q = selected_base();
    let parent = select(&q, coefficients(&q, &[-2, 0, 0, 1]), 1, 2);
    let a = parent.generator().unwrap();
    let polynomial = vec![
        a.scale(&real(-1)).unwrap(),
        parent.constant(real(0)).unwrap(),
        parent.constant(real(0)).unwrap(),
        parent.constant(real(1)).unwrap(),
    ];
    let policy = TestContext::strict();
    let report = discover(&parent, polynomial.clone(), &real(1), &real(2), 8, &policy);
    eprintln!(
        "simple status={:?}, intervals={}",
        report.status,
        report.intervals.len()
    );
    assert_eq!(report.status, OrderedFieldRootIsolationStatus::Isolated);
    assert_eq!(report.intervals.len(), 1);
    let interval = &report.intervals[0];
    let selected = decided(
        parent
            .select(
                polynomial,
                interval.lower.clone(),
                interval.upper.clone(),
                &policy,
            )
            .unwrap(),
    );
    let b = selected.generator().unwrap();
    is_zero(&power(&b, 3).subtract(&selected.lift(&a).unwrap()).unwrap());
    is_zero(
        &power(&b, 9)
            .subtract(&selected.constant(real(2)).unwrap())
            .unwrap(),
    );
    let graph = hypersolve::selected_polynomial_field::SelectedPolynomialDefinition::from_values(
        &[b.clone(), selected.lift(&a).unwrap()],
        10000,
    )
    .unwrap();
    let values = decided(graph.replay(10000, &policy).unwrap());
    is_zero(&power(&values[0], 3).subtract(&values[1]).unwrap());
}

/// Discovers one distinct root of a squared cubic and reuses the original degree-six equation.
#[test]
fn selected_field_repeated_root_discovery_frontier() {
    use hypersolve::OrderedFieldRootIsolationStatus;
    let q = selected_base();
    let parent = select(&q, coefficients(&q, &[-2, 0, 0, 1]), 1, 2);
    let a = parent.generator().unwrap();
    let mut polynomial = coefficients(&parent, &[0, 0, 0, 0, 0, 0, 1]);
    polynomial[0] = power(&a, 2);
    polynomial[3] = a.scale(&real(-2)).unwrap();
    // (t^3-a)^2 has exactly one distinct real root in (1,2). Selection with a
    // supplied interval works; automatic discovery must preserve multiplicity.
    let selected = select(&parent, polynomial.clone(), 1, 2);
    is_zero(
        &power(&selected.generator().unwrap(), 3)
            .subtract(&selected.lift(&a).unwrap())
            .unwrap(),
    );
    let policy = TestContext::strict();
    let report = discover(&parent, polynomial.clone(), &real(1), &real(2), 8, &policy);
    eprintln!(
        "repeated status={:?}, intervals={}",
        report.status,
        report.intervals.len()
    );
    assert_eq!(
        report.status,
        OrderedFieldRootIsolationStatus::Isolated,
        "complete selected-root discovery is still required"
    );
    assert_eq!(report.intervals.len(), 1);
    let interval = &report.intervals[0];
    let discovered = decided(
        parent
            .select(
                polynomial,
                interval.lower.clone(),
                interval.upper.clone(),
                &policy,
            )
            .unwrap(),
    );
    assert_eq!(discovered.defining_polynomial().unwrap().len(), 7);
    let value = discovered.generator().unwrap();
    is_zero(
        &power(&value, 3)
            .subtract(&discovered.lift(&a).unwrap())
            .unwrap(),
    );
    let graph = hypersolve::selected_polynomial_field::SelectedPolynomialDefinition::from_values(
        &[value],
        10000,
    )
    .unwrap();
    let replay = decided(graph.replay(10000, &policy).unwrap());
    is_zero(
        &power(&replay[0], 9)
            .subtract(&replay[0].field().constant(real(2)).unwrap())
            .unwrap(),
    );
}

/// Selects the left/down circle contact and proves the elliptic equation, radius and trim inequalities.
#[test]
fn selected_field_elliptic_contact_discovery_frontier() {
    use hypersolve::BivariatePolynomial;
    use hypersolve::recursive_quadratic_field::compose_bivariate_homogeneous_polynomial;

    // The Boolean-generated corner of y^2=1+x^3 clipped at y=1/2 is
    // q=(a,1/2), where 4a^3+3=0, -1<a<0. Its coordinates are not
    // independently materialized. This is the original radius 1/64 witness.
    let root = selected_root(
        vec![real(3), real(0), real(0), real(4)],
        real(-1),
        real(0),
        13,
    )
    .expect("4a³ + 3 has one root in (−1, 0]");
    let native = support::decided(RecursiveQuadraticField::base(
        vec![root.clone()],
        constant_tensor(1, real(1)),
        constant_tensor(1, real(1)),
    ))
    .unwrap();
    let a = decided(native.retained_root_value(&root)).unwrap();
    let r = fraction(1, 64);
    let zero = native.constant(real(0)).unwrap();
    let one = native.constant(real(1)).unwrap();
    let radius = native.constant(r.clone()).unwrap();
    let x = [
        a.add(&radius).unwrap(),
        zero.clone(),
        a.subtract(&radius).unwrap(),
    ];
    let y = [
        native.constant(fraction(1, 2)).unwrap(),
        native.constant(real(2) * &r).unwrap(),
        native.constant(fraction(1, 2)).unwrap(),
    ];
    let w = [one.clone(), zero, one];
    let source = BivariatePolynomial::new(vec![
        vec![real(-1), real(0), real(1)],
        vec![],
        vec![],
        vec![real(-1)],
    ]);
    let contact = compose_bivariate_homogeneous_polynomial(&source, &x, &y, &w, 3).unwrap();
    let parent = SelectedPolynomialField::from_recursive(native).unwrap();
    let equation: Vec<_> = contact
        .iter()
        .map(|v| parent.import_recursive(v).unwrap())
        .collect();
    eprintln!("elliptic contact: select retained circle root");
    let policy = TestContext::strict();
    let report = discover(&parent, equation.clone(), &real(-4), &real(4), 8, &policy);
    eprintln!(
        "contact status={:?}, intervals={}",
        report.status,
        report.intervals.len()
    );
    assert_eq!(
        report.status,
        hypersolve::OrderedFieldRootIsolationStatus::Isolated
    );
    assert_eq!(report.intervals.len(), 2);
    let interval = report
        .intervals
        .iter()
        .find(|interval| real_order(&interval.upper, &real(-1)).is_lt())
        .expect("original left/down contact must be discovered");
    let field = decided(
        parent
            .select(
                equation,
                interval.lower.clone(),
                interval.upper.clone(),
                &policy,
            )
            .unwrap(),
    );
    let t = field.generator().unwrap();
    let a = field.import_recursive(&a).unwrap();
    let one = field.constant(real(1)).unwrap();
    let t2 = power(&t, 2);
    let denominator = one.add(&t2).unwrap();
    eprintln!("elliptic contact: construct correlated coordinates");
    let dx = decided(
        one.subtract(&t2)
            .unwrap()
            .scale(&r)
            .unwrap()
            .divide(&denominator, &TestContext::strict())
            .unwrap(),
    );
    let dy = decided(
        t.scale(&(real(2) * &r))
            .unwrap()
            .divide(&denominator, &TestContext::strict())
            .unwrap(),
    );
    let x = a.add(&dx).unwrap();
    let y = field.constant(fraction(1, 2)).unwrap().add(&dy).unwrap();
    assert!(x.field().shares_authority(y.field()));
    eprintln!("elliptic contact: replay original source and distance");
    is_zero(
        &power(&y, 2)
            .subtract(&power(&x, 3))
            .unwrap()
            .subtract(&one)
            .unwrap(),
    );
    is_zero(
        &power(&dx, 2)
            .add(&power(&dy, 2))
            .unwrap()
            .subtract(&field.constant(&r * &r).unwrap())
            .unwrap(),
    );
    // The cut remains on the original upper branch between x=-1 and x=a;
    // the right/up circle contact would violate the authored trim.
    for value in [dx, dy] {
        assert_sign(value.sign(&TestContext::strict()), RealSign::Negative);
    }
    assert_sign(
        x.add(&one).unwrap().sign(&TestContext::strict()),
        RealSign::Positive,
    );
    assert_sign(y.sign(&TestContext::strict()), RealSign::Positive);
}

#[path = "support/selected_polynomial_replay.rs"]
mod codec;

/// Runs complete Sturm discovery on a closed range with the requested post-isolation refinement.
fn discover(
    field: &SelectedPolynomialField,
    polynomial: Vec<SelectedPolynomialValue>,
    lower: &Real,
    upper: &Real,
    steps: usize,
    policy: &TestContext,
) -> hypersolve::OrderedFieldRootIsolationReport {
    let mut context = hypersolve::selected_polynomial_field::SelectedPolynomialContext {
        field: field.clone(),
        policy,
    };
    hypersolve::isolate_ordered_field_polynomial_roots_complete(
        polynomial,
        lower,
        upper,
        steps,
        &mut context,
    )
    .unwrap()
}

/// Convolves two nonempty ascending coefficient lists in their shared selected field.
fn product(
    field: &SelectedPolynomialField,
    first: &[SelectedPolynomialValue],
    second: &[SelectedPolynomialValue],
) -> Vec<SelectedPolynomialValue> {
    let mut result = vec![field.constant(real(0)).unwrap(); first.len() + second.len() - 1];
    for (i, a) in first.iter().enumerate() {
        for (j, b) in second.iter().enumerate() {
            result[i + j] = result[i + j].add(&a.multiply(b).unwrap()).unwrap();
        }
    }
    result
}

/// Selects both irrational roots between three represented roots using the original nonmonic equation.
#[test]
fn complete_discovery_keeps_original_multiplicities_and_excludes_exact_roots() {
    use hypersolve::OrderedFieldRootIsolationStatus as Status;
    let q = selected_base();
    // -3(t+2)(t-2)^2 t(t^2-2): endpoints, midpoint and two irrational roots.
    let mut polynomial = coefficients(&q, &[-3]);
    for factor in [&[2, 1][..], &[-2, 1], &[-2, 1], &[0, 1], &[-2, 0, 1]] {
        polynomial = product(&q, &polynomial, &coefficients(&q, factor));
    }
    polynomial.extend(coefficients(&q, &[0, 0]));
    let policy = TestContext::strict();
    for steps in [0, 4] {
        let report = discover(&q, polynomial.clone(), &real(-2), &real(2), steps, &policy);
        assert_eq!(report.status, Status::Isolated);
        assert_eq!(report.intervals.len(), 5);
        for (index, root) in report.intervals.iter().enumerate() {
            if let Some(exact) = &root.exact_root {
                assert_eq!(
                    exact,
                    &real(match index {
                        0 => -2,
                        2 => 0,
                        4 => 2,
                        _ => panic!("unexpected exact root"),
                    })
                );
            } else {
                assert!(index == 1 || index == 3);
                assert!(
                    real_order(&root.lower, &real(-2)).is_gt()
                        && real_order(&root.upper, &real(2)).is_lt()
                );
                assert!(
                    real_order(&root.upper, &real(0)).is_lt()
                        || real_order(&root.lower, &real(0)).is_gt()
                );
                let field = decided(
                    q.select(
                        polynomial.clone(),
                        root.lower.clone(),
                        root.upper.clone(),
                        &policy,
                    )
                    .unwrap(),
                );
                // The selection stores the original relation, including t-2's multiplicity.
                assert_eq!(field.defining_polynomial().unwrap().len(), polynomial.len());
                let value = field.generator().unwrap();
                is_zero(
                    &power(&value, 2)
                        .subtract(&field.constant(real(2)).unwrap())
                        .unwrap(),
                );
                assert_sign(
                    value.sign(&policy),
                    if index == 1 {
                        RealSign::Negative
                    } else {
                        RealSign::Positive
                    },
                );
            }
        }
    }
}

/// Selects the two opposite square roots after the leading coefficient vanishes and joins their fields.
#[test]
fn complete_discovery_resolves_field_degree_drop_and_independent_roots() {
    use hypersolve::OrderedFieldRootIsolationStatus as Status;
    let q = selected_base();
    let parent = select(&q, coefficients(&q, &[-2, 0, 0, 1]), 1, 2);
    let a = parent.generator().unwrap();
    let zero = power(&a, 3)
        .subtract(&parent.constant(real(2)).unwrap())
        .unwrap();
    let polynomial = vec![
        a.scale(&real(-1)).unwrap(),
        parent.constant(real(0)).unwrap(),
        parent.constant(real(1)).unwrap(),
        zero,
    ];
    for policy in [TestContext::strict(), TestContext::approximate()] {
        let report = discover(&parent, polynomial.clone(), &real(-2), &real(2), 3, &policy);
        assert_eq!(report.status, Status::Isolated);
        assert_eq!(report.intervals.len(), 2);
        let values: Vec<_> = report
            .intervals
            .iter()
            .map(|root| {
                let field = decided(
                    parent
                        .select(
                            polynomial.clone(),
                            root.lower.clone(),
                            root.upper.clone(),
                            &policy,
                        )
                        .unwrap(),
                );
                let value = field.generator().unwrap();
                is_zero(&power(&value, 2).subtract(&field.lift(&a).unwrap()).unwrap());
                is_zero(
                    &power(&value, 6)
                        .subtract(&field.constant(real(2)).unwrap())
                        .unwrap(),
                );
                value
            })
            .collect();
        assert_sign(values[0].sign(&policy), RealSign::Negative);
        assert_sign(values[1].sign(&policy), RealSign::Positive);
        let join = decided(
            values[0]
                .field()
                .joined_with(values[1].field(), &policy)
                .unwrap(),
        );
        is_zero(
            &join
                .embed(&values[0])
                .unwrap()
                .add(&join.embed(&values[1]).unwrap())
                .unwrap(),
        );
        assert_eq!(policy.approximations(), 0);
    }
}

/// Separates roots spaced by 2⁻¹⁶⁰ and verifies refinement charges across denied attempts and retries.
#[test]
fn complete_discovery_separates_near_roots_and_refuses_without_partial_success() {
    use hypersolve::OrderedFieldRootIsolationStatus as Status;
    let q = selected_base();
    let small = fraction(1, 1_u64 << 40);
    let small = &small * &small;
    let small = &small * &small;
    let second = real(1) + &small;
    let polynomial = vec![
        q.constant(second.clone()).unwrap(),
        q.constant(-(real(1) + &second)).unwrap(),
        q.constant(real(1)).unwrap(),
    ];
    let policy = TestContext::strict();
    let run = || discover(&q, polynomial.clone(), &real(0), &real(2), 0, &policy);
    let expected = run();
    assert_eq!(expected.status, Status::Isolated);
    assert_eq!(expected.intervals.len(), 2);
    assert!(expected.subdivision_steps >= 160);
    for (interval, value) in expected.intervals.iter().zip([real(1), second]) {
        if let Some(root) = &interval.exact_root {
            assert_eq!(root, &value);
        } else {
            assert!(
                real_order(&interval.lower, &value).is_le()
                    && real_order(&value, &interval.upper).is_le()
            );
            let field = decided(
                q.select(
                    polynomial.clone(),
                    interval.lower.clone(),
                    interval.upper.clone(),
                    &policy,
                )
                .unwrap(),
            );
            is_zero(
                &field
                    .generator()
                    .unwrap()
                    .subtract(&field.constant(value).unwrap())
                    .unwrap(),
            );
        }
    }
    assert!(real_order(&expected.intervals[0].upper, &expected.intervals[1].lower).is_lt());
    for _ in 0..2 {
        for limit in [0, 1, 8] {
            let refusal = with_budget(
                WorkBudget {
                    refinements: limit,
                    promotions: 0,
                },
                || {
                    let report = run();
                    assert_eq!(report.status, Status::BudgetExhausted);
                    assert!(report.intervals.is_empty());
                    report
                },
            );
            assert_eq!(refusal.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(refusal.usage.refinements, limit);
        }
        let retry = with_budget(
            WorkBudget {
                refinements: 1024,
                promotions: 0,
            },
            run,
        );
        assert_eq!(retry.result.unwrap(), expected);
    }
}

/// Distinguishes the zero equation, empty root set, invalid range, multiple endpoint and bounded fallback.
#[test]
fn complete_discovery_keeps_zero_rootless_and_invalid_outcomes_distinct() {
    use hypersolve::OrderedFieldRootIsolationStatus as Status;
    let q = selected_base();
    let policy = TestContext::strict();
    for (p, status) in [
        (vec![], Status::IdenticallyZero),
        (vec![0, 0], Status::IdenticallyZero),
        (vec![1], Status::Isolated),
        (vec![1, 0, 1], Status::Isolated),
    ] {
        let report = discover(&q, coefficients(&q, &p), &real(-2), &real(2), 0, &policy);
        assert_eq!(report.status, status);
        assert!(report.intervals.is_empty());
    }
    for (lower, upper) in [(1, 1), (2, 1)] {
        let report = discover(
            &q,
            coefficients(&q, &[-2, 0, 1]),
            &real(lower),
            &real(upper),
            0,
            &policy,
        );
        assert_eq!(report.status, Status::InvalidInterval);
        assert!(report.intervals.is_empty());
    }
    let rational = discover(
        &q,
        coefficients(&q, &[0, 0, 0, 1]),
        &real(0),
        &real(1),
        0,
        &policy,
    );
    assert_eq!(rational.status, Status::Isolated);
    assert_eq!(rational.intervals.len(), 1);
    assert_eq!(rational.intervals[0].exact_root, Some(real(0)));
    let bounded = hypersolve::isolate_ordered_field_polynomial_roots(
        coefficients(&q, &[4, 0, -4, 0, 1]),
        &real(1),
        &real(2),
        hypersolve::OrderedFieldRootIsolationConfig {
            max_subdivision_depth: 12,
            refinement_steps: 0,
        },
        &mut hypersolve::selected_polynomial_field::SelectedPolynomialContext {
            field: q,
            policy: &policy,
        },
    )
    .unwrap();
    assert_eq!(bounded.status, Status::CompleteFallbackRequired);
    assert!(bounded.intervals.is_empty());
}

/// Discovers and adjoins the unique root of `t^degree = value` in `[1, 2]` for the tower fixtures.
fn discovered_root(value: &SelectedPolynomialValue, degree: usize) -> SelectedPolynomialValue {
    let parent = value.field();
    let mut equation = vec![parent.constant(real(0)).unwrap(); degree + 1];
    equation[0] = value.scale(&real(-1)).unwrap();
    equation[degree] = parent.constant(real(1)).unwrap();
    let policy = TestContext::strict();
    let report = discover(parent, equation.clone(), &real(1), &real(2), 0, &policy);
    assert_eq!(
        report.status,
        hypersolve::OrderedFieldRootIsolationStatus::Isolated
    );
    assert_eq!(report.intervals.len(), 1);
    let interval = &report.intervals[0];
    decided(
        parent
            .select(
                equation,
                interval.lower.clone(),
                interval.upper.clone(),
                &policy,
            )
            .unwrap(),
    )
    .generator()
    .unwrap()
}

/// Writes a cubic and seventh-root selection and requires the receiver to complete another cubic.
#[test]
fn discovered_roots_replay_in_a_fresh_process_and_feed_further_discovery() {
    /// The exact libtest filter also identifies the only accepted harness prefix.
    const CASE: &str = "discovered_root_replay_child";
    use hypersolve::selected_polynomial_field::SelectedPolynomialDefinition;
    let q = selected_base();
    let a = discovered_root(&q.constant(real(2)).unwrap(), 3);
    let b = discovered_root(&a, 7);
    is_zero(
        &power(&b, 21)
            .subtract(&b.field().constant(real(2)).unwrap())
            .unwrap(),
    );
    let graph = SelectedPolynomialDefinition::from_values(&[a, b], 10000).unwrap();
    let wire = codec::encode(&graph);
    assert_eq!(codec::encode(&codec::decode(&wire)), wire);
    let path = std::env::temp_dir().join(format!(
        "hypersolve-root-discovery-{}-{}.json",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::write(&path, wire).unwrap();
    let child = std::process::Command::new(replay_binary::path().unwrap())
        .args(["--exact", CASE, "--nocapture"])
        .env("HYPERSOLVE_ROOT_DISCOVERY_REPLAY", &path)
        .output();
    std::fs::remove_file(path).unwrap();
    let child = child.unwrap();
    let stdout = String::from_utf8(child.stdout).unwrap();
    assert!(
        child.status.success(),
        "{}{}",
        stdout,
        String::from_utf8_lossy(&child.stderr)
    );
    assert!(
        replay_record::unique(&stdout, CASE, REPLAY_RECEIPT) == Some(REPLAY_RECEIPT),
        "expected one discovery receipt: {stdout}"
    );
}

/// Reads the supplied selections, verifies their dependencies and proves the new root raised to 63 equals two.
#[test]
fn discovered_root_replay_child() {
    let Some(path) = std::env::var_os("HYPERSOLVE_ROOT_DISCOVERY_REPLAY") else {
        return;
    };
    let graph = codec::decode(&std::fs::read_to_string(path).unwrap());
    let values = decided(graph.replay(10000, &TestContext::strict()).unwrap());
    let [a, b] = values.as_slice() else {
        panic!("two discovered roots")
    };
    is_zero(
        &power(a, 3)
            .subtract(&a.field().constant(real(2)).unwrap())
            .unwrap(),
    );
    is_zero(&power(b, 7).subtract(a).unwrap());
    let c = discovered_root(b, 3);
    is_zero(&power(&c, 3).subtract(b).unwrap());
    is_zero(
        &power(&c, 63)
            .subtract(&c.field().constant(real(2)).unwrap())
            .unwrap(),
    );
    println!("{REPLAY_RECEIPT}");
}

/// Emitted after the cold receiver proves the degree-63 consequence of its new extension.
const REPLAY_RECEIPT: &str = "verified discovered cubic over replayed seventh root";

/// Forwards field decisions while allowing zero pseudo-remainder eliminations.
struct LimitedRemainder<F>(
    /// Original selected coefficient field and its decision policy.
    F,
);

impl<C, F: hypersolve::OrderedFieldPolynomialContext<C>>
    hypersolve::OrderedFieldPolynomialContext<C> for LimitedRemainder<F>
{
    /// Preserves the underlying arithmetic or decision failure.
    type Error = F::Error;
    /// Keep the wrapped field’s storage error independent of the elimination cap.
    fn storage_error(error: std::collections::TryReserveError) -> Self::Error {
        F::storage_error(error)
    }
    /// Keep the shared denial separate from the local elimination limit.
    fn work_error(denial: hypersolve::work_budget::BudgetExceeded) -> Self::Error {
        F::work_error(denial)
    }
    /// Delegate retention without consuming a remainder elimination.
    fn copy_coefficient(&mut self, value: &C) -> Result<C, Self::Error> {
        self.0.copy_coefficient(value)
    }
    /// Embeds the scalar through the wrapped field.
    fn constant(&mut self, value: &Real) -> Result<C, Self::Error> {
        self.0.constant(value)
    }
    /// Adds without changing either operand’s field.
    fn add(&mut self, a: &C, b: &C) -> Result<C, Self::Error> {
        self.0.add(a, b)
    }
    /// Delegates multiplication in the selected field.
    fn multiply(&mut self, a: &C, b: &C) -> Result<C, Self::Error> {
        self.0.multiply(a, b)
    }
    /// Applies the represented scalar through the original field.
    fn scale(&mut self, value: &C, scale: &Real) -> Result<C, Self::Error> {
        self.0.scale(value, scale)
    }
    /// Preserves the wrapped field’s positive normalization.
    fn normalize_positive_scale(&mut self, values: &mut [C]) -> Result<(), Self::Error> {
        self.0.normalize_positive_scale(values)
    }
    /// Uses the wrapped authoritative sign decision.
    fn sign(&mut self, value: &C) -> Result<std::cmp::Ordering, Self::Error> {
        self.0.sign(value)
    }
    /// Preserves a declined speculative sign.
    fn sign_if_separated(&mut self, value: &C) -> Result<Option<std::cmp::Ordering>, Self::Error> {
        self.0.sign_if_separated(value)
    }
    /// Declines the first required elimination to exercise fallback.
    fn remainder_elimination_budget(&self) -> Option<usize> {
        Some(0)
    }
}

/// Checks that a refused remainder sequence spends no refinement units and can be retried.
#[test]
fn complete_discovery_retains_context_fallback_without_inventing_exhaustion() {
    let q = selected_base();
    let policy = TestContext::strict();
    let mut context = LimitedRemainder(
        hypersolve::selected_polynomial_field::SelectedPolynomialContext {
            field: q.clone(),
            policy: &policy,
        },
    );
    let result = with_budget(WorkBudget::ZERO, || {
        hypersolve::isolate_ordered_field_polynomial_roots_complete(
            coefficients(&q, &[-2, 0, 0, 1]),
            &real(1),
            &real(2),
            4,
            &mut context,
        )
        .unwrap()
    });
    let report = result
        .result
        .expect("no subdivision or promotion was attempted");
    assert_eq!(
        report.status,
        hypersolve::OrderedFieldRootIsolationStatus::CompleteFallbackRequired
    );
    assert!(report.intervals.is_empty());
    assert_eq!(result.usage.refinements, 0);
    assert_eq!(result.usage.promotions, 0);
    let retry = discover(
        &q,
        coefficients(&q, &[-2, 0, 0, 1]),
        &real(1),
        &real(2),
        4,
        &policy,
    );
    assert_eq!(
        retry.status,
        hypersolve::OrderedFieldRootIsolationStatus::Isolated
    );
    assert_eq!(retry.intervals.len(), 1);
}

/// Verifies the selected seventeenth root through its retained cubic parent and the degree-51 consequence.
#[test]
fn complete_discovery_admits_degree_seventeen_over_an_algebraic_field() {
    let q = selected_base();
    let a = discovered_root(&q.constant(real(2)).unwrap(), 3);
    let value = discovered_root(&a, 17);
    is_zero(
        &power(&value, 17)
            .subtract(&value.field().lift(&a).unwrap())
            .unwrap(),
    );
    is_zero(
        &power(&value, 51)
            .subtract(&value.field().constant(real(2)).unwrap())
            .unwrap(),
    );
    assert!(value.field().parent().unwrap().shares_authority(a.field()));
}

/// Checks depth limits during separation, refinement and endpoint exclusion, then selects both signed roots.
#[test]
fn complete_discovery_enforces_local_depth_without_partial_roots_or_poisoning_retry() {
    use hypersolve::{OrderedFieldRootIsolationConfig, OrderedFieldRootIsolationStatus as Status};
    let field = selected_base();
    let policy = TestContext::strict();
    let run = |values: &[i32], lower, upper, depth, refinements| {
        let mut context = hypersolve::selected_polynomial_field::SelectedPolynomialContext {
            field: field.clone(),
            policy: &policy,
        };
        hypersolve::isolate_ordered_field_polynomial_roots_complete_with_config(
            coefficients(&field, values),
            &real(lower),
            &real(upper),
            OrderedFieldRootIsolationConfig {
                max_subdivision_depth: depth,
                refinement_steps: refinements,
            },
            &mut context,
        )
        .unwrap()
    };
    for (values, lower, upper, depth, refinements, steps) in [
        (&[-2, 0, 1][..], -2, 2, 0, 0, 0),
        (&[-2, 0, 1][..], -2, 2, 1, 2, 1),
        (&[0, -2, 0, 1][..], 0, 2, 0, 0, 0),
    ] {
        let report = run(values, lower, upper, depth, refinements);
        assert_eq!(report.status, Status::BudgetExhausted);
        assert!(report.intervals.is_empty());
        assert_eq!(report.subdivision_steps, steps);
    }
    let separated = run(&[-2, 0, 1], -2, 2, 1, 0);
    assert_eq!(separated.status, Status::Isolated);
    assert_eq!(separated.intervals.len(), 2);
    assert_eq!(separated.subdivision_steps, 1);
    for (root, sign) in separated
        .intervals
        .into_iter()
        .zip([RealSign::Negative, RealSign::Positive])
    {
        let selected = decided(
            field
                .select(
                    coefficients(&field, &[-2, 0, 1]),
                    root.lower,
                    root.upper,
                    &policy,
                )
                .unwrap(),
        );
        let value = selected.generator().unwrap();
        assert_sign(value.sign(&policy), sign);
        is_zero(
            &value
                .multiply(&value)
                .unwrap()
                .subtract(&selected.constant(real(2)).unwrap())
                .unwrap(),
        );
    }
    let exact = run(&[0, -2, 0, 1], 0, 2, 32, 3);
    assert_eq!(exact.status, Status::Isolated);
    assert_eq!(exact.intervals.len(), 2);
    assert_eq!(exact.intervals[0].exact_root, Some(real(0)));
    assert!(real_order(&exact.intervals[1].lower, &real(0)).is_gt());
    let control = discover(
        &field,
        coefficients(&field, &[-2, 0, 1]),
        &real(-2),
        &real(2),
        0,
        &policy,
    );
    assert_eq!(control.status, Status::Isolated);
    assert_eq!(control.intervals.len(), 2);
}

/// Counts distinct repeated roots against algebraic endpoints in their own coefficient field.
#[test]
fn selected_value_endpoints_count_distinct_roots_without_projection() {
    use hypersolve::selected_polynomial_field::SelectedPolynomialContext;
    use hypersolve::{
        ordered_field_count_roots_between_values as count,
        ordered_field_polynomial_sign_at_value as sign_at,
    };
    let q = selected_base();
    let field = select(&q, coefficients(&q, &[-2, 0, 0, 1]), 1, 2);
    let a = field.generator().unwrap();
    let one = field.constant(real(1)).unwrap();
    let minus_two = field.constant(real(-2)).unwrap();
    let epsilon = field
        .constant((Real::one() / Real::from(1_u128 << 80)).unwrap())
        .unwrap();
    let below = a.subtract(&epsilon).unwrap();
    let above = a.add(&epsilon).unwrap();
    // -3(t-a)^2(t+1)^2 retains two distinct roots, both repeated.
    let factor = [
        a.scale(&real(-1)).unwrap(),
        one.subtract(&a).unwrap(),
        one.clone(),
    ];
    let mut polynomial = vec![field.constant(real(0)).unwrap(); 5];
    for (i, first) in factor.iter().enumerate() {
        for (j, second) in factor.iter().enumerate() {
            polynomial[i + j] = polynomial[i + j]
                .add(&first.multiply(second).unwrap().scale(&real(-3)).unwrap())
                .unwrap();
        }
    }
    let policy = TestContext::strict();
    let mut context = SelectedPolynomialContext {
        field: field.clone(),
        policy: &policy,
    };
    assert_eq!(
        sign_at(&polynomial, &a, &mut context).unwrap(),
        std::cmp::Ordering::Equal
    );
    for (lower, upper, expected) in [
        (&minus_two, &below, Some(1)),
        (&minus_two, &above, Some(2)),
        (&below, &above, Some(1)),
        (&minus_two, &a, None),
        (&a, &above, None),
        (&above, &below, None),
        (&a, &a, None),
    ] {
        assert_eq!(
            count(&polynomial, lower, upper, &mut context).unwrap(),
            expected
        );
    }
    assert_eq!(
        count(
            &[field.constant(real(0)).unwrap()],
            &below,
            &above,
            &mut context
        )
        .unwrap(),
        None
    );
    assert_eq!(
        count(
            &[field.constant(real(-3)).unwrap()],
            &below,
            &above,
            &mut context
        )
        .unwrap(),
        Some(0)
    );
}

#[path = "support/replay_binary.rs"]
mod replay_binary;

#[path = "support/replay_record.rs"]
mod replay_record;

/// Both field adapters must reject a stopped empty-row evaluation even
/// though it needs no coefficient operation. A fresh scope needs no units.
#[test]
fn empty_sign_observes_work_in_both_exact_fields() {
    use hypersolve::{
        classification::UncertaintyReason::BudgetExhausted,
        ordered_field_polynomial_sign_at_value as sign,
        recursive_quadratic_field::{
            RecursiveQuadraticOrderedFieldContext, RecursiveQuadraticOrderedFieldError,
        },
        selected_polynomial_field::{SelectedPolynomialContext, SelectedPolynomialError},
        work_budget::consume,
    };
    use std::cmp::Ordering;

    for factory in [TestContext::strict, TestContext::approximate] {
        let policy = factory();
        let mut native = RecursiveQuadraticOrderedFieldContext {
            field: quadratic_base(1, 1),
            policy: factory(),
        };
        let point = native.field.constant(real(1)).unwrap();
        let field = SelectedPolynomialField::from_recursive(native.field.clone()).unwrap();
        let imported = field.import_recursive(&point).unwrap();
        let mut selected = SelectedPolynomialContext {
            field,
            policy: &policy,
        };
        let stopped = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
            assert!(matches!(
                sign(&[], &imported, &mut selected),
                Err(SelectedPolynomialError::Uncertain(BudgetExhausted))
            ));
            assert!(matches!(
                sign(&[], &point, &mut native),
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(
                    BudgetExhausted
                ))
            ));
        });
        assert_eq!(
            stopped.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                sign(&[], &imported, &mut selected).unwrap(),
                Ordering::Equal
            );
            assert_eq!(sign(&[], &point, &mut native).unwrap(), Ordering::Equal);
        })
        .result
        .unwrap();
        assert_eq!(native.policy.approximations(), 0);
        assert_eq!(policy.approximations(), 0);
    }
}
