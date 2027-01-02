//! Project warmed restrictions into intersection tables. Refusal must not
//! publish geometry or invalidate a previously certified source chart.

use super::*;
use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{after_denial, assert_same_point, point};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// Reverse the middle of (2t, 0) across the knot at t=1. The source
/// intervals are [1, 3/2] then [1/2, 1], each visited backwards.
fn reversed_trim(policy: &CurveContext) -> Curve2 {
    let source = Curve2::try_polynomial_bspline(
        1,
        vec![point(0, 0), point(2, 0), point(4, 0)],
        vec![0.into(), 0.into(), 1.into(), 2.into(), 2.into()],
    )
    .unwrap();
    let part = source
        .authored_subrange(r!(1 / 2).into(), r!(3 / 2).into(), policy)
        .unwrap()
        .unwrap()
        .reversed_raw(policy)
        .unwrap();
    let cached = part
        .restricted_source_spans(policy, CurveOperation2::Intersection)
        .unwrap()
        .unwrap();
    assert_eq!(cached.len(), 2);
    part
}

/// Interrupt only the projected row. A subsequent read must still
/// expose both original charts and the correct local cuts.
#[test]
fn cancel_cached_projection() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let part = reversed_trim(&policy);
        let query = || spans(&part, &policy);
        let blocked =
            |reason| ExactCurveError::blocked(CurveOperation2::Intersection, part.family(), reason);
        let token = CancellationToken::new();
        let run = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            let stopped = interrupt_workspace_for::<Span, _>(2, 0, Some(token.clone()), query);
            assert_eq!(stopped.err(), Some(blocked(BudgetExhausted)));
        });
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        after_denial(|| assert_eq!(query().err(), Some(blocked(BudgetExhausted))));
        let row = query().unwrap();
        assert_eq!(row.len(), 2);
        for (span, k) in row.iter().zip([1, 0]) {
            assert!(span.reversed);
            assert_eq!(span.chart.endpoints(), (&Real::from(k), &Real::from(k + 1)));
            let lower = if k == 1 { Real::zero() } else { r!(1 / 2) };
            assert_eq!(span.range.start(), &lower.clone().into());
            assert_eq!(span.range.end(), &(lower + r!(1 / 2)).into());
        }
    }
}

/// Only the second operand has a two-slot table. Attribute its refusal
/// to both operands and replay the transverse crossing at x=5/2.
#[test]
fn retry_cached_pair() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let part = reversed_trim(&policy);
        let vertical = Curve2::try_from(
            crate::LineSeg2::try_new(
                Point2::new(r!(5 / 2), (-1).into()),
                Point2::new(r!(5 / 2), Real::one()),
            )
            .unwrap(),
        )
        .unwrap();
        let query = || intersect(&vertical, &part, &policy, None);
        assert_eq!(
            refuse_workspace_for::<Span, _>(2, query).err(),
            Some(ExactCurveError::blocked_pair(
                CurveOperation2::Intersection,
                vertical.family(),
                part.family(),
                StorageUnavailable,
            ))
        );
        let report = query().unwrap();
        assert!(report.is_complete());
        assert_eq!(report.span_pair_count(), 2);
        assert!(report.overlaps().is_empty());
        let [contact] = report.contacts() else {
            panic!("expected a single crossing")
        };
        assert_same_point(
            contact.point(),
            &Point2::new(r!(5 / 2), Real::zero()).into(),
            &policy,
        );
    }
}

/// Refusing the three affine controls during homogeneous promotion
/// must identify both supports in query order, even for the second
/// operand. The parabola (2t, 4t(1-t)) crosses x=1 at (1,1).
#[test]
fn refused_rational_promotion() {
    let arc = Curve2::try_from(crate::QuadraticBezier2::new(
        point(0, 0),
        point(1, 2),
        point(2, 0),
    ))
    .unwrap();
    let chord = Curve2::try_line(point(1, 0).into(), point(1, 2).into()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (first, second, sign) in [
            (&arc, &chord, hyperreal::RealSign::Positive),
            (&chord, &arc, hyperreal::RealSign::Negative),
        ] {
            let query = || intersect(first, second, &policy, None);
            assert_eq!(
                refuse_workspace_for::<Point2, _>(3, query).err(),
                Some(ExactCurveError::blocked_pair(
                    CurveOperation2::Intersection,
                    first.family(),
                    second.family(),
                    StorageUnavailable
                ))
            );
            let report = query().unwrap();
            assert!(report.is_complete());
            assert!(report.overlaps().is_empty());
            let [contact] = report.contacts() else {
                panic!("expected one contact")
            };
            assert_same_point(contact.point(), &point(1, 1).into(), &policy);
            assert!(contact.is_certified_transverse());
            assert_eq!(contact.tangent_cross_sign(), Some(sign));
        }
    }
}

/// Refuse the span row, then verify that retry retains the curve's
/// branch without allocating a separate copy of the selected graph.
#[test]
fn one_polynomial_owner() {
    use crate::PolynomialCurveBranch2;
    use crate::bezier_offset::matching_rows;
    let graph = crate::test_support::polynomial_diagonal();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || spans(&graph, &policy);
        assert_eq!(
            refuse_workspace_for::<Span, _>(1, query).err(),
            Some(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                graph.family(),
                StorageUnavailable
            ))
        );
        let mut projected = None;
        let count =
            matching_rows::<PolynomialCurveBranch2>(1, || projected = Some(query().unwrap()));
        let row = projected.unwrap();
        assert_eq!(row.len(), 1);
        let CurveSupport2::Polynomial(branch) = &row[0].support else {
            panic!("expected the selected diagonal")
        };
        assert_eq!(branch.as_ref(), graph.polynomial_branch().unwrap());
        assert_eq!(row[0].range, *graph.parameter_domain());
        assert_eq!(count, 0);
        assert!(std::ptr::eq(&**branch, graph.polynomial_branch().unwrap()));
    }
}

/// Local positive root of 2t⁶ − 1. Mapping it through either adjacent
/// span needs a seven-coefficient homogeneous substitution.
fn sextic_location(span: usize) -> CurveLocation2 {
    let root = crate::test_support::strict_parameter(
        vec![r!(-1), r!(0), r!(0), r!(0), r!(0), r!(0), r!(2)],
        r!(0),
        r!(1),
    );
    CurveLocation2::new(
        span,
        CurveSpanRange2::from_affine_chart(&r!(2), &Real::from(2 * span as i32)),
        crate::BezierParameter2::Algebraic(root).into(),
    )
}

/// A refused lift is terminal even when the other operand would
/// distinguish two contacts. The retry compares different visits.
#[test]
fn contact_lift_refusal_stops_deduplication() {
    use crate::bezier_offset::refuse_matching_row;
    let contact = |span, t: Real| CurveIntersectionContact2 {
        first: sextic_location(span),
        second: CurveLocation2::new(0, CurveSpanRange2::from_endpoints(r!(0), r!(1)), t.into()),
        point: point(0, 0).into(),
        certified_transverse: false,
        tangent_cross_sign: None,
    };
    let existing = [contact(0, r!(0))];
    let candidate = contact(1, r!(1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || matching_contact_index(&existing, &candidate, &policy);
        for skip in 0..2 {
            assert_eq!(
                refuse_matching_row::<hyperreal::Rational, _>(7, skip, query),
                Classification::Uncertain(StorageUnavailable)
            );
            assert_eq!(query(), Classification::Decided(None));
        }
    }
}

/// Refusing the first affine substitution must cost exactly one failed
/// lift. The second substitution needs the same row on an ordinary retry.
#[test]
fn diagonal_stops_at_first_lift() {
    use crate::bezier_offset::{allocations, refuse_matching_row};
    let a = sextic_location(0);
    let b = sextic_location(1);
    let family = CurveFamily2::Nurbs;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || on_identity_diagonal(&a, &b, family, &policy);
        let blocked =
            ExactCurveError::blocked(CurveOperation2::Intersection, family, StorageUnavailable);
        let baseline = || decided(a.parameter_with_policy(&policy), family);
        let start = allocations();
        let left = refuse_matching_row::<hyperreal::Rational, _>(7, 0, baseline);
        let middle = allocations();
        let both = refuse_matching_row::<hyperreal::Rational, _>(7, 0, query);
        let end = allocations();
        assert_eq!(left.err(), Some(blocked.clone()));
        assert_eq!(both, Err(blocked.clone()));
        assert_eq!(
            (middle.0 - start.0, middle.1 - start.1),
            (end.0 - middle.0, end.1 - middle.1)
        );
        assert_eq!(
            refuse_matching_row::<hyperreal::Rational, _>(7, 1, query),
            Err(blocked)
        );
        assert_eq!(query(), Ok(false));
    }
}
