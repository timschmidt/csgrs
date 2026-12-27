//! Closed rectangle boundaries are part of the original zero-set domain.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::bivariate_arithmetic::{bivariate_specialize_first, bivariate_specialize_second};
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateCurveTopology, BivariateTopologyConfig, BivariateTopologyError,
    decompose_bivariate_curve,
};
use hypersolve::{BivariatePolynomial, RealInterval, UnivariateSturmSequence, work_budget};

/// Require exact Sturm counts in independent endpoint and strip checks.
const STRICT: PredicatePolicy = PredicatePolicy::STRICT;

/// Construct ascending integer coefficient rows indexed by first-coordinate power.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}

/// Build a closed rectangle from ordered integer endpoints.
fn rectangle(x0: i32, x1: i32, y0: i32, y1: i32) -> BivariateCurveDomain {
    BivariateCurveDomain {
        first: [x0.into(), x1.into()],
        second: [y0.into(), y1.into()],
    }
}

/// Count distinct roots on a closed rational interval by restoring the lower endpoint to the Sturm count.
fn closed_count(row: &[Real], lower: &Real, upper: &Real) -> usize {
    // The rational Sturm API counts (lower, upper]; closed fibers include
    // the lower root separately. This does not use the algebraic-fiber counter.
    UnivariateSturmSequence::from_coefficients(row, STRICT)
        .unwrap()
        .root_count(lower, upper, STRICT)
        .unwrap()
        + usize::from(Real::eval_poly(row, lower).definitely_zero())
}

/// Check slab counts and separator signs against the original equation, including closed event fibers at rational abscissas.
fn audit(topology: &BivariateCurveTopology) {
    let domain = topology.domain();
    for slab in topology.slabs() {
        let row = bivariate_specialize_first(topology.equation(), slab.sample()).unwrap();
        assert_eq!(
            closed_count(&row, &domain.second[0], &domain.second[1]),
            slab.arcs().len()
        );
        assert_eq!(slab.roots().len(), slab.arcs().len());
        for proof in slab.connections().iter().flatten() {
            for y in proof.separators() {
                let row = bivariate_specialize_second(topology.equation(), y).unwrap();
                assert!(
                    RealInterval::evaluate_power_basis(&row, proof.first_interval())
                        .unwrap()
                        .strict_nonzero_sign()
                        .is_some()
                );
            }
            let row = bivariate_specialize_first(topology.equation(), proof.sample()).unwrap();
            for (band, &count) in proof.separators().windows(2).zip(proof.root_counts()) {
                let lower = if band[0].exact_rational_normal_form().unwrap()
                    < domain.second[0].exact_rational_normal_form().unwrap()
                {
                    &domain.second[0]
                } else {
                    &band[0]
                };
                let upper = if band[1].exact_rational_normal_form().unwrap()
                    > domain.second[1].exact_rational_normal_form().unwrap()
                {
                    &domain.second[1]
                } else {
                    &band[1]
                };
                assert_eq!(closed_count(&row, lower, upper), count);
            }
            assert_eq!(proof.root_counts().iter().sum::<usize>(), slab.arcs().len());
        }
    }
    for event in topology.events() {
        if let Some(x) = event.parameter().exact_point_witness() {
            let row = bivariate_specialize_first(topology.equation(), x).unwrap();
            assert_eq!(
                closed_count(&row, &domain.second[0], &domain.second[1]),
                event.roots().len()
            );
        }
    }
}

/// Rebuild checked topology from the retained source after independently auditing the first graph.
fn build(equation: BivariatePolynomial, domain: BivariateCurveDomain) -> BivariateCurveTopology {
    let topology =
        decompose_bivariate_curve(&equation, &domain, BivariateTopologyConfig::default()).unwrap();
    assert_eq!(topology.equation(), &equation);
    assert_eq!(topology.domain(), &domain);
    audit(&topology);
    assert_eq!(
        decompose_bivariate_curve(&equation, &domain, topology.config()).unwrap(),
        topology
    );
    topology
}

/// Count incoming and outgoing slab branches at each ordered event root.
fn incidence(topology: &BivariateCurveTopology) -> Vec<Vec<(usize, usize)>> {
    let mut result: Vec<Vec<_>> = topology
        .events()
        .iter()
        .map(|event| vec![(0, 0); event.roots().len()])
        .collect();
    for (index, slab) in topology.slabs().iter().enumerate() {
        for arc in slab.arcs() {
            result[index][arc.left_root()].1 += 1;
            result[index + 1][arc.right_root()].0 += 1;
        }
    }
    result
}

/// The original closed square with both coordinates between minus two and two.
fn domain() -> BivariateCurveDomain {
    BivariateCurveDomain {
        first: [(-2).into(), 2.into()],
        second: [(-2).into(), 2.into()],
    }
}

/// Require exact boundary ordinates, ordered incidence, complete strip counts and reproducible source replay.
fn assert_horizontal_topology(topology: &BivariateCurveTopology, ordinates: &[i32]) {
    audit(topology);
    assert_eq!(topology.domain(), &domain());
    assert_eq!(topology.events().len(), 2);
    assert_eq!(topology.slabs().len(), 1);
    for event in topology.events() {
        assert_eq!(event.roots().len(), ordinates.len());
        for (root, y) in event.roots().iter().zip(ordinates) {
            assert_eq!(root.exact_root.as_ref(), Some(&Real::from(*y)));
        }
    }
    let slab = &topology.slabs()[0];
    assert_eq!(slab.arcs().len(), ordinates.len());
    for (index, arc) in slab.arcs().iter().enumerate() {
        assert_eq!((arc.left_root(), arc.right_root()), (index, index));
    }
    assert!(slab.connections().iter().all(Option::is_some));
    for proof in slab.connections().iter().flatten() {
        assert_eq!(proof.root_counts(), vec![1; ordinates.len()]);
    }
    assert_eq!(
        topology
            .rational_fiber(&Real::zero(), Default::default())
            .unwrap()
            .roots()
            .len(),
        ordinates.len()
    );
    assert_eq!(
        decompose_bivariate_curve(topology.equation(), topology.domain(), topology.config())
            .unwrap(),
        *topology
    );
}

/// Verify the lower and upper boundary lines each span the full closed square.
#[test]
fn original_horizontal_boundary_component_is_a_complete_closed_graph() {
    // Preserve the original lower-boundary blocker fixture and its reflected upper boundary.
    for (constant, ordinate) in [(2, -2), (-2, 2)] {
        let equation = BivariatePolynomial::new(vec![vec![constant.into(), 1.into()]]);
        let topology =
            decompose_bivariate_curve(&equation, &domain(), BivariateTopologyConfig::default())
                .unwrap();
        assert_eq!(topology.equation(), &equation);
        assert_horizontal_topology(&topology, &[ordinate]);
    }
}

/// Keep both roots of the horizontal quadratic in order through both events and their slab.
#[test]
fn both_horizontal_boundary_factors_retain_distinct_components() {
    let equation = BivariatePolynomial::new(vec![vec![(-4).into(), 0.into(), 1.into()]]);
    let topology =
        decompose_bivariate_curve(&equation, &domain(), BivariateTopologyConfig::default())
            .unwrap();
    assert_eq!(topology.equation(), &equation);
    assert_horizontal_topology(&topology, &[-2, 2]);
}

/// The initial exterior separator and the one obtained on the last allowed
/// halving are both eligible to certify a boundary component.
#[test]
fn exterior_separator_uses_the_last_admitted_candidate() {
    let config = |max_refinement_rounds| BivariateTopologyConfig {
        max_refinement_rounds,
        ..Default::default()
    };
    for (outside, lo, hi, separator_index) in [(-1, 0, 1, 0), (1, -1, 0, 1)] {
        let domain = rectangle(-1, 1, lo, hi);
        let boundary = polynomial(&[&[0, 1]]);
        let adjacent = polynomial(&[&[0, -outside, 1]]);
        assert_eq!(
            decompose_bivariate_curve(&adjacent, &domain, config(0)),
            Err(BivariateTopologyError::RefinementLimit)
        );
        for (source, rounds, distance) in [(&boundary, 0, 1), (&adjacent, 1, 2)] {
            let graph = decompose_bivariate_curve(source, &domain, config(rounds)).unwrap();
            audit(&graph);
            assert_eq!(incidence(&graph), vec![vec![(0, 1)], vec![(1, 0)]]);
            let expected = (Real::from(outside) / Real::from(distance)).unwrap();
            for strip in graph.slabs()[0].connections() {
                let strip = strip.as_ref().unwrap();
                assert_eq!(strip.separators()[separator_index], expected);
                assert_eq!(strip.root_counts(), &[1]);
            }
            let fiber = graph
                .rational_fiber(&Real::zero(), config(rounds).fiber)
                .unwrap();
            assert_eq!(fiber.roots().len(), 1);
            assert_eq!(fiber.roots()[0].exact_root.as_ref(), Some(&Real::zero()));
        }
    }
}

/// Retain both sides of the parabola and of the horizontal line at their common tangent.
#[test]
fn boundary_tangency_retains_both_incident_graphs() {
    // y(y-x^2)=0: both branches are inside, with a four-valent contact at (0,0).
    let topology = build(
        polynomial(&[&[0, 0, 1], &[], &[0, -1]]),
        rectangle(-1, 1, 0, 2),
    );
    assert_eq!(
        incidence(&topology),
        vec![vec![(0, 1), (0, 1)], vec![(2, 2)], vec![(1, 0), (1, 0)]]
    );
    assert_eq!(
        topology
            .slabs()
            .iter()
            .map(|slab| slab.arcs().len())
            .collect::<Vec<_>>(),
        vec![2, 2]
    );
    for slab in topology.slabs() {
        let fiber = topology
            .rational_fiber(slab.sample(), Default::default())
            .unwrap();
        assert_eq!(fiber.roots()[0].exact_root.as_ref(), Some(&Real::zero()));
        assert_eq!(
            fiber.roots()[1].exact_root.as_ref(),
            Some(&(slab.sample() * slab.sample()))
        );
    }
}

/// Clip the slanted branch at its entry while retaining both sides of the boundary line.
#[test]
fn boundary_crossing_retains_only_the_closed_domain_sides() {
    // y(y-x)=0: the slanted branch enters at the boundary node and exits at (1,1).
    let topology = build(polynomial(&[&[0, 0, 1], &[0, -1]]), rectangle(-1, 1, 0, 1));
    assert_eq!(
        incidence(&topology),
        vec![vec![(0, 1)], vec![(1, 2)], vec![(1, 0), (1, 0)]]
    );
    assert_eq!(
        topology
            .slabs()
            .iter()
            .map(|slab| slab.arcs().len())
            .collect::<Vec<_>>(),
        vec![1, 2]
    );
}

/// Keep a circle and its tangent boundary line with the expected degrees at all five events.
#[test]
fn circle_tangent_to_boundary_component_keeps_loop_and_line() {
    // y * (x^2 + (y-1)^2 - 1): the circle touches the retained y=0 line.
    let topology = build(
        polynomial(&[&[0, 0, -2, 1], &[], &[0, 1]]),
        rectangle(-2, 2, 0, 3),
    );
    assert_eq!(
        incidence(&topology),
        vec![
            vec![(0, 1)],
            vec![(1, 1), (0, 2)],
            vec![(2, 2), (1, 1)],
            vec![(1, 1), (2, 0)],
            vec![(1, 0)],
        ]
    );
    assert_eq!(
        topology
            .slabs()
            .iter()
            .map(|slab| slab.arcs().len())
            .collect::<Vec<_>>(),
        vec![1, 3, 3, 1]
    );
    for (event, x) in topology.events().iter().zip([-2, -1, 0, 1, 2]) {
        assert_eq!(
            event.parameter().exact_point_witness(),
            Some(&Real::from(x))
        );
    }
}

/// Retain the interior loop and the disjoint upper horizontal edge of the original fixture.
#[test]
fn original_circle_and_upper_boundary_fixture_retains_both_components() {
    // Original documented blocker: (y-1)(16x^2+16y^2-4) in [-1,1]^2.
    let topology = build(
        polynomial(&[&[4, -4, -16, 16], &[], &[-16, 16]]),
        rectangle(-1, 1, -1, 1),
    );
    assert_eq!(
        incidence(&topology),
        vec![
            vec![(0, 1)],
            vec![(0, 2), (1, 1)],
            vec![(2, 0), (1, 1)],
            vec![(1, 0)]
        ]
    );
    assert_eq!(
        topology
            .slabs()
            .iter()
            .map(|slab| slab.arcs().len())
            .collect::<Vec<_>>(),
        vec![1, 3, 1]
    );
}

/// Verify ordered branch incidence at the two selected roots of x squared minus two.
#[test]
fn algebraic_boundary_crossings_keep_selected_event_fibers() {
    // y(y-x^2+2)=0 enters the upper half-plane at x=+/-sqrt(2).
    let topology = build(
        polynomial(&[&[0, 2, 1], &[], &[0, -1]]),
        rectangle(-2, 2, 0, 3),
    );
    assert_eq!(
        incidence(&topology),
        vec![
            vec![(0, 1), (0, 1)],
            vec![(2, 1)],
            vec![(1, 2)],
            vec![(1, 0), (1, 0)],
        ]
    );
    assert_eq!(
        topology
            .slabs()
            .iter()
            .map(|slab| slab.arcs().len())
            .collect::<Vec<_>>(),
        vec![2, 1, 2]
    );
    for event in &topology.events()[1..3] {
        assert!(event.parameter().exact_point_witness().is_none());
        assert!(event.parameter().is_valid());
        assert_eq!(event.roots().len(), 1);
        assert_eq!(event.roots()[0].exact_root.as_ref(), Some(&Real::zero()));
        // The only interior roots of the projection satisfy x^2=2.
        assert_eq!(
            closed_count(
                &[(-2).into(), 0.into(), 1.into()],
                &event.parameter().interval.lower,
                &event.parameter().interval.upper
            ),
            1
        );
    }
}

/// Distinguish zero from the interior root at two to the power minus eighty and exclude the exterior root.
#[test]
fn nearby_boundary_and_interior_components_do_not_merge() {
    let small = (Real::one() / Real::from(1 << 20)).unwrap();
    let small = &small * &small;
    let small = &small * &small; // 2^-80, with a third component just outside.
    let equation =
        BivariatePolynomial::new(vec![vec![0.into(), -(&small * &small), 0.into(), 1.into()]]);
    let topology = build(equation, rectangle(-1, 1, 0, 1));
    assert_eq!(
        incidence(&topology),
        vec![vec![(0, 1), (0, 1)], vec![(1, 0), (1, 0)]]
    );
    let fiber = topology
        .rational_fiber(&Real::zero(), Default::default())
        .unwrap();
    assert_eq!(fiber.roots().len(), 2);
    assert_eq!(fiber.roots()[0].exact_root.as_ref(), Some(&Real::zero()));
    assert_eq!(fiber.roots()[1].exact_root.as_ref(), Some(&small));
}

/// Require typed promotion-budget exhaustion and replay the complete graph with a fresh budget.
#[test]
fn boundary_components_preserve_budget_failure_and_retry() {
    let equation = polynomial(&[&[0, 0, -2, 1], &[], &[0, 1]]);
    let rectangle = rectangle(-2, 2, 0, 3);
    let denied = work_budget::with_budget(work_budget::WorkBudget::ZERO, || {
        let result = decompose_bivariate_curve(&equation, &rectangle, Default::default());
        assert_eq!(result, Err(BivariateTopologyError::BudgetExhausted));
        result
    });
    assert_eq!(
        denied.result.unwrap_err(),
        work_budget::BudgetExceeded::new(work_budget::WorkKind::AlgebraicPromotion, 0, 0, 1)
            .unwrap()
    );
    assert_eq!(denied.usage, work_budget::WorkUsage::default());
    let recovered = work_budget::with_budget(
        work_budget::WorkBudget {
            refinements: 100000,
            promotions: 100000,
        },
        || decompose_bivariate_curve(&equation, &rectangle, Default::default()),
    );
    let topology = recovered.result.unwrap().unwrap();
    assert_eq!(topology, build(equation, rectangle));
}

/// Check the defining power of a horizontal line and the whole vertical interval in a mixed equation.
#[test]
fn boundary_repetition_and_vertical_intervals_keep_multiplicity() {
    let rectangle = rectangle(-1, 1, 0, 1);
    let equation = polynomial(&[&[0, 0, 1]]);
    let topology = decompose_bivariate_curve(&equation, &rectangle, Default::default()).unwrap();
    assert_eq!(topology.equation(), &equation);
    assert_eq!(
        topology
            .events()
            .iter()
            .map(|e| e.roots().len())
            .collect::<Vec<_>>(),
        vec![1, 1]
    );
    assert_eq!(topology.slabs().len(), 1);
    assert_eq!(topology.slabs()[0].arcs().len(), 1);
    assert_eq!(
        topology.repeated_factorization().unwrap().factors()[0].exponent(),
        2
    );
    let equation = polynomial(&[&[], &[0, 1]]); // xy=0, original full witness.
    let topology = decompose_bivariate_curve(&equation, &rectangle, Default::default()).unwrap();
    assert_eq!(topology.equation(), &equation);
    assert_eq!(topology.domain(), &rectangle);
    assert_eq!(topology.vertical_components().len(), 1);
    assert_eq!(topology.vertical_components()[0].defining_exponent(), 1);
    assert!(topology.events().iter().all(|e| e.roots().len() == 1));
    assert!(topology.slabs().iter().all(|s| s.arcs().len() == 1));
    assert_eq!(
        topology.rational_fiber(&Real::zero(), Default::default()),
        Err(BivariateTopologyError::VerticalComponent)
    );
    assert_eq!(
        decompose_bivariate_curve(&polynomial(&[&[0]]), &rectangle, Default::default()),
        Err(BivariateTopologyError::ZeroPolynomial)
    );
}
