//! Public archive allocation failures and syntax admission against an independent JSON tree.

use hyperbrep::{
    ArchiveLimitExceeded, ArchiveLimits, ArchiveResource, PersistenceError, Point3, RawModel, Real,
    builder,
};
use serde_json::{Value, json};

/// A 2 × 3 × 4 solid with exact volume 24 and repeatable archive bytes.
fn cuboid() -> hyperbrep::Model {
    builder::cuboid(
        Point3::origin(),
        Point3::new(Real::from(2), Real::from(3), Real::from(4)),
    )
    .unwrap()
    .into_model()
}

/// Encode the cuboid before varying byte, depth or token allowances.
fn source() -> String {
    cuboid().to_json().unwrap()
}

/// Install the shared single-thread allocation fault injector in this harness.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// Exercise the public JSON path so an unchecked reservation fails the
/// test even if a lower layer also offers a fallible entry point.
fn refuse_export(model: &hyperbrep::Model, layout: std::alloc::Layout) {
    use hyperbrep::{BuildError, GeometryError};

    let failure = test_allocation::refuse(Some(layout), 0, || model.to_json()).unwrap_err();
    assert_eq!(
        failure,
        PersistenceError::Build(BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
}

/// Refuse each variable-length array of a clamped semicircle. A retry
/// must replay the same projective control at infinity and knot sequence.
#[test]
fn refused_planar_export_preserves_the_spline() {
    use hyperbrep::{ModelBuilder, Pcurve};
    use hypercurve::{Curve2, HomogeneousControl2 as H, NurbsCurve2, SplinePeriodicity2};
    use std::alloc::Layout;

    let curve = NurbsCurve2::from_homogeneous_controls(
        2,
        vec![
            H::new(1.into(), 0.into(), 1.into()),
            H::new(0.into(), 1.into(), 0.into()),
            H::new((-1).into(), 0.into(), 1.into()),
        ],
        [0, 0, 0, 1, 1, 1].map(Real::from).to_vec(),
        SplinePeriodicity2::NonPeriodic,
    )
    .unwrap();
    let mut builder = ModelBuilder::new();
    builder
        .pcurve(Pcurve::new(Curve2::try_from(curve).unwrap()))
        .unwrap();
    let model = builder.finish().unwrap();
    let expected = model.to_json().unwrap();
    for layout in [
        Layout::array::<[Real; 3]>(3).unwrap(),
        Layout::array::<Real>(6).unwrap(),
    ] {
        refuse_export(&model, layout);
        assert_eq!(model.to_json().unwrap(), expected);
        let rebuilt = model.to_raw().unwrap().validate().unwrap();
        assert_eq!(rebuilt.to_json().unwrap(), expected);
    }
}

/// The fiber y³ = 2 requires one copy of its four-coefficient row
/// in the owned definition. Export must reuse it and preserve the
/// original planar failure when that first reservation is refused.
#[test]
fn fiber_equation_moves_into_the_archive() {
    use hyperbrep::{BuildError, GeometryError, ModelBuilder, Pcurve};
    use hypercurve::{Curve2, CurvePointDefinition2, ExactCurveError, Point2, UncertaintyReason};
    use std::alloc::Layout;
    let source = CurvePointDefinition2::PolynomialFiber {
        equation: hypersolve::BivariatePolynomial::new(vec![
            [0, 0, 0, 1].map(Real::from).to_vec(),
            vec![(-1).into()],
        ]),
        parameter: Real::from(2).into(),
        root: hypersolve::IsolatedRootInterval {
            lower: 1.into(),
            upper: 2.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap();
    let mut builder = ModelBuilder::new();
    let curve = Curve2::try_line(source.clone(), Point2::from_values(3, 1).into()).unwrap();
    builder.pcurve(Pcurve::new(curve)).unwrap();
    let model = builder.finish().unwrap();
    let layout = Some(Layout::array::<Real>(4).unwrap());
    let failure = test_allocation::refuse(layout, 0, || model.to_raw());
    assert!(
        matches!(failure, Err(PersistenceError::Build(BuildError::Geometry(
        GeometryError::PlanarCurve(ExactCurveError::Blocked(blocker))
    ))) if blocker.reason() == UncertaintyReason::StorageUnavailable)
    );
    let (raw, second) = test_allocation::try_refuse(layout, 1, || model.to_raw());
    assert_eq!(second, None);
    let loaded = raw.unwrap().validate().unwrap();
    let point = loaded.pcurves().next().unwrap().geometry().curve().start();
    assert!(point.coincides_with(&source).unwrap());
    assert_eq!(loaded.to_json().unwrap(), model.to_json().unwrap());
}

/// For t > 0 with 2t² = 1, retain (x+x², y) of (7−2t, 3+t²).
/// The guard proof imports the linear x coordinate before reducing y.
/// Refuse the coordinate, remainder, integer rows and interval boxes
/// for the weight and sign in turn. Preserve each cause before fallback.
#[test]
fn nonlinear_image_guard_refusal_stops_export() {
    use hyperbrep::{BuildError, GeometryError, ModelBuilder, Pcurve};
    use hypercurve::{
        BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
        BezierParameterPolynomial, Curve2, CurvePointDefinition2, ExactCurveError, Point2,
        RationalMap2, UncertaintyReason,
    };
    use hypersolve::BivariatePolynomial;
    use std::alloc::Layout;
    let t = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis([-1, 0, 2].map(Real::from).to_vec())
            .unwrap(),
        BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
    )
    .unwrap();
    let source = CurvePointDefinition2::RationalExpression {
        parameter: BezierParameter2::Algebraic(t),
        x_numerator: vec![7.into(), (-2).into()],
        y_numerator: vec![3.into(), 0.into(), 1.into()],
        denominator: vec![1.into()],
    }
    .into_point()
    .unwrap();
    let map = RationalMap2::new(
        [
            BivariatePolynomial::new(vec![vec![0.into()], vec![1.into()], vec![1.into()]]),
            BivariatePolynomial::new(vec![vec![0.into(), 1.into()]]),
        ],
        BivariatePolynomial::new(vec![vec![1.into()]]),
    );
    let point = source.rational_image(&map).unwrap();
    let mut builder = ModelBuilder::new();
    let line = Curve2::try_line(point.clone(), Point2::from_values(3, 1).into()).unwrap();
    builder.pcurve(Pcurve::new(line)).unwrap();
    let model = builder.finish().unwrap();
    let expected = model.to_json().unwrap();
    let layout = Some(Layout::array::<Real>(2).unwrap());
    for skip in 0..=5 {
        let definition = test_allocation::refuse(layout, skip, || point.definition());
        assert!(
            matches!(definition, Err(ExactCurveError::Blocked(b))
            if b.reason() == UncertaintyReason::StorageUnavailable),
            "definition row {skip}"
        );
        let raw = test_allocation::refuse(layout, skip, || model.to_raw());
        assert!(
            matches!(raw, Err(PersistenceError::Build(BuildError::Geometry(
            GeometryError::PlanarCurve(ExactCurveError::Blocked(b))
        ))) if b.reason() == UncertaintyReason::StorageUnavailable),
            "archive row {skip}"
        );
        let loaded = model.to_raw().unwrap().validate().unwrap();
        let start = loaded.pcurves().next().unwrap().geometry().curve().start();
        assert!(start.coincides_with(&point).unwrap());
        let CurvePointDefinition2::RationalImage {
            source: prior,
            map: retained,
        } = start.definition().unwrap()
        else {
            panic!("missing rational image")
        };
        assert_eq!(retained, map);
        assert!(prior.coincides_with(&source).unwrap());
        assert_eq!(loaded.to_json().unwrap(), expected);
    }
}

/// Refuse storage for the cuboid's eight vertex flags during public
/// export. The original model must still yield the exact solid on retry.
#[test]
fn refused_export_preserves_the_model() {
    use std::alloc::Layout;

    let model = cuboid();
    let flags = Layout::array::<bool>(model.vertices().len()).unwrap();
    refuse_export(&model, flags);
    let raw = model.to_raw().unwrap();
    let json = raw.to_json().unwrap();
    assert_eq!(json, model.to_json().unwrap());
    let rebuilt = raw.validate().unwrap();
    assert_eq!(
        rebuilt.solids().next().unwrap().volume().unwrap(),
        Real::from(24)
    );
    assert_eq!(rebuilt.to_json().unwrap(), json);
}

/// Count container depth and tokens on a parsed JSON tree independently of the byte
/// scanner. Object keys count as tokens.
fn tree_usage(value: &Value) -> (usize, usize) {
    let children: Vec<_> = match value {
        Value::Array(values) => values.iter().map(tree_usage).collect(),
        Value::Object(values) => values.values().map(tree_usage).collect(),
        _ => return (0, 1),
    };
    let keys = value.as_object().map_or(0, |object| object.len());
    (
        1 + children.iter().map(|c| c.0).max().unwrap_or(0),
        1 + keys + children.iter().map(|c| c.1).sum::<usize>(),
    )
}

/// Set the three syntax caps to the measured bytes, depth and tokens of this fixture.
fn exact_limits(json: &str) -> ArchiveLimits {
    let tree: Value = serde_json::from_str(json).unwrap();
    let (nesting_depth, tokens) = tree_usage(&tree);
    ArchiveLimits {
        input_bytes: json.len(),
        nesting_depth,
        tokens,
        ..ArchiveLimits::default()
    }
}

/// Check the typed resource, allowance and observation, including the exposed error
/// source.
fn exhausted(json: &str, limits: ArchiveLimits, expected: ArchiveLimitExceeded) {
    let error = RawModel::from_json(json, &limits).unwrap_err();
    assert_eq!(error, PersistenceError::ResourceLimit(expected));
    assert!(std::error::Error::source(&error).is_some());
    assert!(error.to_string().contains("limit exceeded"));
}

/// Lower each measured syntax cap by one, then reload at the inclusive boundary and check
/// canonical bytes and volume.
#[test]
fn each_input_limit_accepts_its_boundary_and_allows_an_exact_retry() {
    let json = source();
    let limits = exact_limits(&json);
    for resource in [
        ArchiveResource::InputBytes,
        ArchiveResource::NestingDepth,
        ArchiveResource::Tokens,
    ] {
        let mut reduced = limits;
        let allowance = match resource {
            ArchiveResource::InputBytes => &mut reduced.input_bytes,
            ArchiveResource::NestingDepth => &mut reduced.nesting_depth,
            ArchiveResource::Tokens => &mut reduced.tokens,
            _ => unreachable!("this test enumerates syntax limits"),
        };
        *allowance -= 1;
        let expected = ArchiveLimitExceeded {
            resource,
            limit: *allowance,
            observed: *allowance + 1,
        };
        exhausted(&json, reduced, expected);
        let loaded = RawModel::from_json(&json, &limits)
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(loaded.to_json().unwrap(), json);
        assert_eq!(
            loaded.solids().next().unwrap().volume().unwrap(),
            Real::from(24)
        );
    }
}

/// Check the byte charge for a padded UTF-8 document and retry with its full byte length.
#[test]
fn whitespace_and_multibyte_strings_consume_the_byte_allowance() {
    let mut tree: Value = serde_json::from_str(&source()).unwrap();
    tree["ignored"] = json!("π 😀");
    let json = format!(" \t\r\n{tree}\n ");
    let limits = exact_limits(&json);
    let reduced = ArchiveLimits {
        input_bytes: json.chars().count(),
        ..limits
    };
    exhausted(
        &json,
        reduced,
        ArchiveLimitExceeded {
            resource: ArchiveResource::InputBytes,
            limit: reduced.input_bytes,
            observed: json.len(),
        },
    );
    RawModel::from_json(&json, &limits)
        .unwrap()
        .validate()
        .unwrap();
}

/// Verify exact token charging inside quoted input and preservation of the geometry on
/// replay.
#[test]
fn quoted_delimiters_and_escapes_do_not_inflate_structure_counts() {
    let mut tree: Value = serde_json::from_str(&source()).unwrap();
    tree["quote\"\\[]{}"] = json!([
        "{{[[]]}}",
        "\" \\ \\\" \\u005b",
        "π\n\t",
        true,
        null,
        -1.25e30
    ]);
    let json = tree.to_string();
    let limits = exact_limits(&json);
    let parsed = RawModel::from_json(&json, &limits).unwrap();
    assert_eq!(parsed.validate().unwrap().to_json().unwrap(), source());
    exhausted(
        &json,
        ArchiveLimits {
            tokens: limits.tokens - 1,
            ..limits
        },
        ArchiveLimitExceeded {
            resource: ArchiveResource::Tokens,
            limit: limits.tokens - 1,
            observed: limits.tokens,
        },
    );
}

/// Check that syntax limits also cover skipped fields and precede version and syntax
/// diagnostics.
#[test]
fn unknown_fields_consume_limits_before_version_or_record_decoding() {
    // The version is intentionally old: admission must precede the header pass.
    // Avoid a recursive value tree so the hostile fixture itself is stack-safe.
    let deep = format!(
        "{{\"version\":8,\"ignored\":{}0{}}}",
        "[".repeat(50_000),
        "]".repeat(50_000)
    );
    let limits = ArchiveLimits {
        nesting_depth: 16,
        ..ArchiveLimits::default()
    };
    exhausted(
        &deep,
        limits,
        ArchiveLimitExceeded {
            resource: ArchiveResource::NestingDepth,
            limit: 16,
            observed: 17,
        },
    );
    let wide = format!("{{\"version\":8,\"ignored\":[{}0]}}", "0,".repeat(20_000));
    let limits = ArchiveLimits {
        tokens: 32,
        ..ArchiveLimits::default()
    };
    exhausted(
        &wide,
        limits,
        ArchiveLimitExceeded {
            resource: ArchiveResource::Tokens,
            limit: 32,
            observed: 33,
        },
    );
    exhausted(
        "not JSON",
        ArchiveLimits {
            input_bytes: 0,
            ..ArchiveLimits::default()
        },
        ArchiveLimitExceeded {
            resource: ArchiveResource::InputBytes,
            limit: 0,
            observed: 8,
        },
    );
}

/// Distinguish invalid JSON, incomplete current archives and recognized unsupported
/// versions.
#[test]
fn admission_does_not_replace_json_or_version_validation() {
    let limits = ArchiveLimits::default();
    let archive = source();
    let encoded: Value = serde_json::from_str(&archive).unwrap();
    let version = encoded["version"].as_u64().unwrap();
    for invalid in [
        "{".to_owned(),
        format!(r#"{{"version":{version},"bad":"\q"}}"#),
        format!(r#"{{"version":{version},"bad":[true false]}}"#),
        archive + " false",
        json!({"version":version}).to_string(),
    ] {
        assert!(matches!(
            RawModel::from_json(&invalid, &limits),
            Err(PersistenceError::Json(_))
        ));
    }
    assert!(matches!(
        RawModel::from_json(r#"{"version":8}"#, &limits),
        Err(PersistenceError::UnsupportedVersion(8))
    ));
    assert!(matches!(
        RawModel::from_json(r#"{"version":9}"#, &limits),
        Err(PersistenceError::UnsupportedVersion(9))
    ));
}
