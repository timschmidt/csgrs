//! Selected-source SVG replay, invalid-selector diagnostics and work-budget retry.
#![cfg(feature = "svg-io")]

use csgrs::errors::{ValidationError, ValidationErrorKind};
use csgrs::io::{
    IoError,
    svg::{export_svg, import_svg},
};
use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Curve2, CurveParameterRange2, CurvePath2, CurveRegion2,
    ExactCurveError, Point2, QuadraticBezier2, Real,
};
use std::fmt::Write;

#[test]
/// Replays a quadratic restricted at the selected root of `2t² - 1`.
/// Checks source geometry retention and both endpoints after further restriction.
fn svg_adapter_replays_selected_source_before_further_restriction() {
    let point = |x: i32, y: i32| Point2::new(x.into(), y.into());
    let source: Curve2 = QuadraticBezier2::new(point(0, 0), point(1, 2), point(2, 0))
        .try_into()
        .unwrap();
    let beta = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                (-1).into(),
                0.into(),
                2.into(),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(
                (Real::one() / Real::from(2)).unwrap(),
                (Real::from(3) / Real::from(4)).unwrap(),
            )
            .unwrap(),
        )
        .unwrap(),
    );
    let curve = source
        .restrict_source(
            CurveParameterRange2::try_new(Real::zero().into(), beta.clone().into()).unwrap(),
        )
        .unwrap();
    // At beta, 4 beta (1 - beta) = 4 beta - 2.
    let end = hypercurve::CurveParameter2::from(beta.clone())
        .affine_point(2.into(), 0.into(), 4.into(), (-2).into())
        .unwrap();
    let path = CurvePath2::try_new(vec![curve]).unwrap();
    let document = export_svg(&CurveRegion2::empty(), &[], &[path]).unwrap();
    let (region, wires, paths) = import_svg(&document).unwrap();
    assert!(region.is_empty() && wires.is_empty());
    assert_eq!(paths.len(), 1);
    assert_eq!(paths[0].curves().len(), 1);
    let imported = &paths[0].curves()[0];
    assert_eq!(
        imported.source_restriction().unwrap().0.geometry(),
        source.geometry()
    );
    assert!(imported.end().coincides_with(&end).unwrap());
    let smaller = imported
        .restrict_source(
            CurveParameterRange2::try_new(
                (Real::one() / Real::from(2)).unwrap().into(),
                beta.into(),
            )
            .unwrap(),
        )
        .unwrap();
    assert!(smaller.end().coincides_with(&end).unwrap());
    assert!(smaller.start().coincides_with(&point(1, 1).into()).unwrap());
}

#[test]
/// Rejects an unused HCP4 root selector for `t² + 1` with a typed invalid-input cause.
/// An empty final path must not hide an invalid definition graph.
fn invalid_native_selector_keeps_its_typed_cause_at_the_svg_adapter() {
    // HCP4 with one selected-root record for t² + 1 on (0, 1).
    // The invalid definition must be rejected even though the final path is empty.
    let mut bytes = b"HCP4\x00\x00\x00\x01\x02\x00\x00\x00\x03".to_vec();
    for value in [1, 0, 1, 0, 1] {
        let encoded = Real::from(value).to_bytes();
        bytes.extend_from_slice(&u32::try_from(encoded.len()).unwrap().to_be_bytes());
        bytes.extend(encoded);
    }
    bytes.extend_from_slice(&0_u32.to_be_bytes());
    let mut extension = String::from("4:");
    for byte in bytes {
        write!(&mut extension, "{byte:02x}").unwrap();
    }
    let document = format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="none" stroke="black" data-hypercurve-path="{extension}" d="M0 0 L1 1"/></svg>"#
    );
    let error = import_svg(&document).unwrap_err();
    let IoError::Construction {
        format: "SVG",
        line: None,
        source,
    } = error
    else {
        panic!("typed SVG replay failure required: {error:?}")
    };
    assert_eq!(source.kind(), ValidationErrorKind::InvalidInput);
    assert!(matches!(
        source,
        ValidationError::ExactCurve(ExactCurveError::Invalid { .. })
    ));
}

#[test]
/// Preserves typed arrangement exhaustion at zero refinements and completes a larger-budget retry.
/// Retry checks a nonempty filled region with no stroke carriers, not full set equivalence.
fn svg_arrangement_failure_keeps_its_exact_budget_cause_at_the_adapter() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let document =
        "<svg xmlns='http://www.w3.org/2000/svg'><path d='M0 0 C0 3 3 -3 3 0 Z'/></svg>";
    let denied = with_budget(
        WorkBudget {
            refinements: 0,
            promotions: 4096,
        },
        || {
            let error = import_svg(document).unwrap_err();
            let IoError::Construction {
                format: "SVG",
                line: None,
                source,
            } = error
            else {
                panic!("typed SVG arrangement failure required: {error:?}");
            };
            assert!(
                matches!(source, ValidationError::ExactCurve(ExactCurveError::Blocked(ref blocker)) if blocker.reason()==hypercurve::UncertaintyReason::BudgetExhausted)
            );
        },
    );
    let exhausted = denied.result.unwrap_err();
    assert_eq!(exhausted.limit(), 0);
    assert_eq!(exhausted.used(), 0);
    let retry = with_budget(
        WorkBudget {
            refinements: 16,
            promotions: 4096,
        },
        || import_svg(document),
    );
    let (region, wires, paths) = retry.result.unwrap().unwrap();
    assert!(!region.is_empty() && wires.is_empty() && paths.is_empty());
}
