//! Separate storage failure from a graph that misses the square.

use super::*;
use crate::test_support::decided_ok;

/// The padded map (4t−1)/2 crosses the horizontal square edges
/// at 1/4 and 3/4. The numerator copy and N−D each need one row.
/// The latter can go directly into root isolation.
#[test]
fn graph_square_edge_storage() {
    let mut numerator = vec![r!(0); 37];
    numerator[..2].clone_from_slice(&[r!(-1), r!(4)]);
    let map = CurveIntersectionParameterLiftMap {
        cofactor_row: 0,
        numerator_coefficients: numerator,
        denominator_coefficients: vec![r!(2)],
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            rational_parameter_component_domains(
                &map,
                &[r!(8)],
                &mut RationalParameterImageMap2::new(
                    &map.numerator_coefficients,
                    &map.denominator_coefficients,
                    &policy,
                ),
                &policy,
            )
        };
        let check = || {
            let partition = decided_ok(run()).unwrap();
            assert!(partition.isolated_points.is_empty());
            let [(domain, std::cmp::Ordering::Less)] = partition.domains.as_slice() else {
                panic!("one increasing branch")
            };
            assert_eq!(domain.retained_start.scalar(), Some(&r!(1 / 4)));
            assert_eq!(domain.retained_end.scalar(), Some(&r!(3 / 4)));
            assert_eq!(domain.lifted_start.scalar(), Some(&r!(0)));
            assert_eq!(domain.lifted_end.scalar(), Some(&r!(1)));
        };
        crate::test_support::check_rational_dispatch((30, 2), check);
        assert_eq!(matching_rows::<Real>(37, check), 2);
        for skip in 0..2 {
            assert!(matches!(
                crate::storage::interrupt_workspace_for::<Real, _>(37, skip, None, run),
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ));
            let token = crate::CancellationToken::new();
            let denied = hypersolve::work_budget::with_cancellable_budget(
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    assert!(matches!(
                        crate::storage::interrupt_workspace_for::<Real, _>(
                            37,
                            skip,
                            Some(token.clone()),
                            run
                        ),
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    ));
                },
            );
            assert_eq!(
                denied.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            check();
        }
    }
}

/// An identically zero denominator normally declines the chart.
/// Work denial must remain distinct from that geometric outcome.
#[test]
fn graph_square_edge_denied_degenerate() {
    let map = CurveIntersectionParameterLiftMap {
        cofactor_row: 0,
        numerator_coefficients: vec![r!(1)],
        denominator_coefficients: vec![r!(0)],
    };
    let policy = CurveContext::STRICT;
    let run = || {
        rational_parameter_component_domains(
            &map,
            &[r!(0)],
            &mut RationalParameterImageMap2::new(
                &map.numerator_coefficients,
                &map.denominator_coefficients,
                &policy,
            ),
            &policy,
        )
    };
    crate::test_support::after_denial(|| {
        assert!(matches!(
            run().unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        ))
    });
    assert!(decided_ok(run()).is_none());
}
