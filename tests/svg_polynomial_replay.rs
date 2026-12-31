//! Implicit polynomial SVG source validation, typed failures and continued exact operations.
#![cfg(feature = "svg-io")]

use csgrs::errors::{ValidationError, ValidationErrorKind};
use csgrs::io::{
    IoError,
    svg::{export_svg, import_svg},
};
use hypercurve::{CurvePath2, CurveRegion2, Point2, PolynomialCurveSet2, Real};
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, BivariateTopologyError,
    decompose_bivariate_curve,
};
use hypersolve::{AlgebraicFiberRootIsolationConfig, BivariatePolynomial};
use std::error::Error;
use std::fmt::Write;

/// Encodes an HCP5 polynomial source with no boundary roots to test eager graph validation.
/// Domain entries are the two ordered coordinate intervals; small fixture lengths
/// must fit u32. Remaining topology limits are fixed in the byte fixture.
fn unused_source(equation: &[&[i32]], domain: [i32; 4], max_degree: u32) -> String {
    // A version-5 compound graph with one source and no boundary roots.
    // Every source is still validated before the empty region is published.
    let mut bytes = b"HCP5".to_vec();
    bytes.extend_from_slice(&1_u32.to_be_bytes());
    bytes.push(29);
    bytes.extend_from_slice(&u32::try_from(equation.len()).unwrap().to_be_bytes());
    let write_real = |bytes: &mut Vec<u8>, value| {
        let value = Real::from(value).to_bytes();
        bytes.extend_from_slice(&u32::try_from(value.len()).unwrap().to_be_bytes());
        bytes.extend(value);
    };
    for row in equation {
        bytes.extend_from_slice(&u32::try_from(row.len()).unwrap().to_be_bytes());
        for value in *row {
            write_real(&mut bytes, *value);
        }
    }
    for value in domain {
        write_real(&mut bytes, value);
    }
    for value in [max_degree, 128, 128, 128, 64, 128, 64] {
        bytes.extend_from_slice(&value.to_be_bytes());
    }
    bytes.extend_from_slice(&0_u32.to_be_bytes());
    let mut extension = String::from("5:");
    for byte in bytes {
        write!(&mut extension, "{byte:02x}").unwrap();
    }
    format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="black" fill-rule="evenodd" data-hypercurve-path="{extension}" d=""/></svg>"#
    )
}

/// Checks SVG format context, native polynomial error identity and its public category.
fn expect_source_error(
    document: &str,
    expected: BivariateTopologyError,
    kind: ValidationErrorKind,
) {
    let error = import_svg(document).unwrap_err();
    let modeling = error
        .source()
        .unwrap()
        .downcast_ref::<ValidationError>()
        .unwrap();
    assert_eq!(
        modeling
            .source()
            .unwrap()
            .downcast_ref::<BivariateTopologyError>(),
        Some(&expected)
    );
    let IoError::Construction {
        format: "SVG",
        line: None,
        source,
    } = error
    else {
        panic!("typed polynomial reconstruction error required: {error:?}");
    };
    assert_eq!(source.kind(), kind);
    assert!(matches!(source, ValidationError::PolynomialTopology(error) if error==expected));
}

/// A native SVG error exposes the solver rejection before the modeling adapter runs.
#[test]
fn svg_native_topology_source() {
    let document = unused_source(&[&[0]], [-1, 1, -1, 1], 8);
    let error = hypercurve::import_svg_document(&document).unwrap_err();
    assert_eq!(
        error,
        hypercurve::SvgError::PolynomialTopology(BivariateTopologyError::ZeroPolynomial)
    );
    assert_eq!(
        error
            .source()
            .unwrap()
            .downcast_ref::<BivariateTopologyError>(),
        Some(&BivariateTopologyError::ZeroPolynomial)
    );
}

/// Check every solver category, including causes that cannot be forced by an SVG
/// fixture alone. The native and modeling errors must expose the same leaf.
#[test]
fn polynomial_error_sources_and_categories() {
    use BivariateTopologyError as Cause;
    use ValidationErrorKind as Kind;
    for (cause, kind) in [
        (Cause::InvalidDomain, Kind::InvalidInput),
        (Cause::ParameterOutsideDomain, Kind::InvalidInput),
        (Cause::ZeroPolynomial, Kind::InvalidInput),
        (Cause::VerticalComponent, Kind::Unsupported),
        (Cause::UnsupportedCoefficient, Kind::Unsupported),
        (Cause::DegreeLimit, Kind::ResourceExhausted),
        (Cause::RefinementLimit, Kind::ResourceExhausted),
        (Cause::BudgetExhausted, Kind::ResourceExhausted),
        (Cause::StorageUnavailable, Kind::ResourceUnavailable),
        (Cause::Undecided, Kind::Undecided),
    ] {
        let native = hypercurve::SvgError::PolynomialTopology(cause);
        let modeling = ValidationError::from(cause);
        assert_eq!(modeling.kind(), kind);
        let message = cause.to_string();
        assert!(!message.is_empty());
        assert_ne!(message, format!("{cause:?}"));
        for error in [&native as &dyn Error, &modeling] {
            let leaf = error.source().unwrap();
            assert_eq!(leaf.downcast_ref::<Cause>(), Some(&cause));
            assert!(leaf.source().is_none());
            assert!(error.to_string().contains(&message));
        }
    }
}

#[test]
/// Import invalid domains, a zero polynomial and over-budget sources before
/// retrying a valid empty model. Check vertical components and storage refusal
/// directly at the diagnostic boundary without forcing an allocation failure.
fn svg_adapter_preserves_polynomial_failure_categories() {
    let parabola: &[&[i32]] = &[&[1, 2], &[], &[-2]];
    expect_source_error(
        &unused_source(parabola, [1, -1, -1, 1], 8),
        BivariateTopologyError::InvalidDomain,
        ValidationErrorKind::InvalidInput,
    );
    expect_source_error(
        &unused_source(&[&[0]], [-1, 1, -1, 1], 8),
        BivariateTopologyError::ZeroPolynomial,
        ValidationErrorKind::InvalidInput,
    );
    assert_eq!(
        ValidationError::PolynomialTopology(BivariateTopologyError::VerticalComponent).kind(),
        ValidationErrorKind::Unsupported,
    );
    assert_eq!(
        ValidationError::PolynomialTopology(BivariateTopologyError::StorageUnavailable).kind(),
        ValidationErrorKind::ResourceUnavailable,
    );
    expect_source_error(
        &unused_source(parabola, [-1, 1, -1, 1], 0),
        BivariateTopologyError::DegreeLimit,
        ValidationErrorKind::ResourceExhausted,
    );
    let valid = unused_source(parabola, [-1, 1, -1, 1], 8);
    let denied = hypersolve::work_budget::with_budget(
        hypersolve::work_budget::WorkBudget::ZERO,
        || {
            expect_source_error(
                &valid,
                BivariateTopologyError::BudgetExhausted,
                ValidationErrorKind::ResourceExhausted,
            );
        },
    );
    assert!(denied.result.is_err());
    let (region, wires, paths) = import_svg(&valid).unwrap();
    assert!(region.is_empty() && wires.is_empty() && paths.is_empty());
}

#[test]
/// Validates unused and retained vertical sources, checking the image equation across charts.
/// Checks exact endpoints, midpoint, subdivision, reversal and deterministic serialization.
fn svg_adapter_retains_vertical_sources_for_further_operations() {
    let (region, wires, paths) =
        import_svg(&unused_source(&[&[0], &[1]], [-1, 1, -1, 1], 8)).unwrap();
    assert!(region.is_empty() && wires.is_empty() && paths.is_empty());

    // The same source must also survive when a boundary actually uses it.
    let equation = BivariatePolynomial::new(vec![vec![0.into()], vec![1.into()]]);
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [(-1).into(), 1.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    let source = PolynomialCurveSet2::from_topology(
        topology,
        AlgebraicFiberRootIsolationConfig::default(),
    )
    .unwrap();
    assert_eq!(source.curves().len(), 1);
    let path = CurvePath2::try_new(source.curves().to_vec()).unwrap();
    let text = export_svg(&CurveRegion2::empty(), &[], &[path]).unwrap();
    let (region, wires, paths) = import_svg(&text).unwrap();
    assert!(region.is_empty() && wires.is_empty());
    assert_eq!(paths.len(), 1);
    assert_eq!(paths[0].curves().len(), 1);
    let curve = &paths[0].curves()[0];
    // A vertical source uses the transposed native chart. Check its image
    // equation rather than confusing chart coordinates with image coordinates.
    assert!(
        curve
            .polynomial_branch()
            .unwrap()
            .certify_polynomial_identity(&equation)
            .is_decided()
    );
    let bottom = Point2::from_values(0, -1).into();
    let middle = Point2::from_values(0, 0).into();
    let top = Point2::from_values(0, 1).into();
    assert!(curve.start().coincides_with(&bottom).unwrap());
    assert!(curve.end().coincides_with(&top).unwrap());
    assert!(
        curve
            .point_at(&Real::zero().into())
            .unwrap()
            .coincides_with(&middle)
            .unwrap()
    );
    let (left, right) = curve.split_at(Real::zero().into()).unwrap();
    assert!(left.start().coincides_with(&bottom).unwrap());
    assert!(left.end().coincides_with(&middle).unwrap());
    assert!(right.start().coincides_with(&middle).unwrap());
    assert!(right.end().coincides_with(&top).unwrap());
    let reversed = curve.reversed().unwrap();
    assert!(reversed.start().coincides_with(&top).unwrap());
    assert!(reversed.end().coincides_with(&bottom).unwrap());
    assert_eq!(export_svg(&region, &wires, &paths).unwrap(), text);
}

#[test]
/// Replays the implicit parabola `1 + 2y - 2x² = 0` and subdivides its retained branch.
/// Checks equation identity, split incidence, original endpoints and stable export bytes.
fn svg_adapter_retains_polynomial_sources_for_further_subdivision() {
    let equation =
        BivariatePolynomial::new(vec![vec![1.into(), 2.into()], vec![], vec![(-2).into()]]);
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [(-1).into(), 1.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    let source = PolynomialCurveSet2::from_topology(
        topology,
        AlgebraicFiberRootIsolationConfig::default(),
    )
    .unwrap();
    assert_eq!(source.curves().len(), 1);
    let path = CurvePath2::try_new(source.curves().to_vec()).unwrap();
    let text = export_svg(&CurveRegion2::empty(), &[], &[path]).unwrap();
    let (region, wires, paths) = import_svg(&text).unwrap();
    assert!(region.is_empty() && wires.is_empty());
    assert_eq!(paths.len(), 1);
    assert_eq!(paths[0].curves().len(), 1);
    let curve = &paths[0].curves()[0];
    assert_eq!(
        curve.polynomial_branch().unwrap().topology().equation(),
        &equation
    );
    let (left, right) = curve.split_at(Real::zero().into()).unwrap();
    assert!(left.end().coincides_with(&right.start()).unwrap());
    assert!(
        left.start()
            .coincides_with(&source.curves()[0].start())
            .unwrap()
    );
    assert!(right.end().coincides_with(&source.curves()[0].end()).unwrap());
    assert_eq!(export_svg(&region, &wires, &paths).unwrap(), text);
}
