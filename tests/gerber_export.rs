//! Gerber grid regressions at the public projection and serialization boundary.
#![cfg(feature = "gerber-io")]

use csgrs::{
    GeometryCertainty, GeometryContext, Real, curve,
    io::{
        IoError,
        gerber::{GerberExportOptions, export_gerber_with_options_and_context, import_gerber},
    },
};
use gerber_types::{CoordinateFormat, CoordinateMode, Unit, ZeroOmission};
use hypercurve::{BooleanOp, CurveRegion2};

/// Exercise the same output grid under both native decision policies.
const POLICIES: [GeometryContext; 2] =
    [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512];

/// Encode absolute millimeters at a caller-selected field width.
fn options(integer: u8, decimal: u8, omission: ZeroOmission) -> GerberExportOptions {
    GerberExportOptions {
        unit: Unit::Millimeters,
        coordinate_format: CoordinateFormat::new(
            omission,
            CoordinateMode::Absolute,
            integer,
            decimal,
        ),
    }
}

/// Require a certified native projection before inspecting the lossy ASCII payload.
fn encoded(
    region: &CurveRegion2,
    format: GerberExportOptions,
    policy: GeometryContext,
) -> String {
    let result = export_gerber_with_options_and_context(region, format, policy).unwrap();
    assert_eq!(result.certainty, GeometryCertainty::Certified);
    String::from_utf8(result.value).unwrap()
}

/// Signed 249 millionths used to truncate one grid step toward zero on every first write.
#[test]
fn gerber_signed_grid_round_trip() {
    let input = b"%FSLAX46Y46*%\n%MOMM*%\nG36*\nX-249Y0D02*\nX249Y0D01*\nX249Y1000000D01*\nX-249Y1000000D01*\nX-249Y0D01*\nG37*\nM02*\n";
    let region = import_gerber(input).unwrap().0;
    for policy in POLICIES {
        for (omission, digits) in [
            (ZeroOmission::Leading, "249"),
            (ZeroOmission::Trailing, "0000000249"),
        ] {
            let format = options(4, 6, omission);
            let bytes = encoded(&region, format, policy);
            for sign in ["", "-"] {
                assert!(bytes.contains(&format!("X{sign}{digits}Y0D0")), "{bytes}");
            }
            let restored = import_gerber(bytes.as_bytes()).unwrap().0;
            assert_eq!(restored.filled_area().unwrap(), region.filled_area().unwrap());
            assert_eq!(encoded(&restored, format, policy), bytes);
        }
    }
}

/// Use exact dyadic ties, a binary value just below a decimal tie, and an exact
/// five-inch span to distinguish one rounding from truncation or scaled f64 rounding.
#[test]
fn gerber_nearest_grid_ties_and_units() {
    for policy in POLICIES {
        for (width, decimal, expected) in [
            (0.25, 1, "2"),
            (0.75, 1, "8"),
            (2.675, 2, "267"),
            (0.00000075, 6, "1"),
        ] {
            let region =
                curve::rectangle(Real::try_from(width).unwrap(), 1, GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .unwrap();
            let text = encoded(&region, options(1, decimal, ZeroOmission::Leading), policy);
            assert!(text.contains(&format!("X{expected}Y0D0")), "{text}");
        }
        let inches = GerberExportOptions {
            unit: Unit::Inches,
            ..options(1, 0, ZeroOmission::Leading)
        };
        let tie = curve::square(Real::try_from(63.5).unwrap(), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        assert!(encoded(&tie, inches, policy).contains("X2Y2D0"));
        let text = encoded(
            &curve::square(127, GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            inches,
            policy,
        );
        assert!(text.contains("%MOIN*%") && text.contains("X5Y5D0"), "{text}");
    }
}

/// Reject invalid digit counts before unchecked dependency powers and subtractions.
#[test]
fn gerber_invalid_field_widths() {
    let region = curve::square(1, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    for policy in POLICIES {
        for (integer, decimal) in [(0, 6), (7, 6), (13, 6), (255, 6), (4, 7), (4, 255)] {
            let result = export_gerber_with_options_and_context(
                &region,
                options(integer, decimal, ZeroOmission::Leading),
                policy,
            );
            assert!(
                matches!(result, Err(IoError::MalformedInput(_))),
                "{integer}.{decimal} {result:?}"
            );
        }
    }
}

/// A rounding carry may cross the field limit in either direction on either axis.
#[test]
fn gerber_post_rounding_range() {
    for policy in POLICIES {
        for omission in [ZeroOmission::Leading, ZeroOmission::Trailing] {
            for (x, y, axis) in [
                (8.5, 0., "x"),
                (-9.5, 0., "x"),
                (0., 8.5, "y"),
                (0., -9.5, "y"),
            ] {
                let region = curve::translated(
                    &curve::square(1, GeometryContext::STRICT)
                        .and_then(csgrs::GeometryOutcome::require_certified)
                        .unwrap(),
                    Real::try_from(x).unwrap(),
                    Real::try_from(y).unwrap(),
                    csgrs::GeometryContext::STRICT,
                )
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap();
                let result = export_gerber_with_options_and_context(
                    &region,
                    options(1, 0, omission),
                    policy,
                );
                assert!(
                    matches!(
                        result,
                        Err(IoError::UnrepresentableCoordinate { format: "Gerber", field, .. })
                            if field == axis
                    ),
                    "{result:?}"
                );
            }
        }
    }
}

/// The material and each owned hole must retain a nonzero signed area.
/// The triangle rounds from counterclockwise to clockwise on the integer grid.
#[test]
fn gerber_rejects_collapsed_or_reversed_rings() {
    let thin = curve::rectangle(Real::try_from(0.25).unwrap(), 1, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    let cut = curve::square(4, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap()
        .boolean_region(
            &curve::translated(&thin, 1, 1, csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            BooleanOp::Difference,
        )
        .unwrap();
    let triangle = curve::polygon(
        &[[0.0, 0.0], [1.49, 0.51], [1.51, 1.49]]
            .map(|p| p.map(|x| Real::try_from(x).unwrap())),
        GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .unwrap();
    let flat = curve::polygon(
        &[[0., 0.], [1., 0.25], [2., 0.]].map(|p| p.map(|v| Real::try_from(v).unwrap())),
        GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .unwrap();
    for policy in POLICIES {
        for ring in [&thin, &cut, &triangle, &flat] {
            let result = export_gerber_with_options_and_context(
                ring,
                options(1, 0, ZeroOmission::Leading),
                policy,
            );
            assert!(
                matches!(
                    result,
                    Err(IoError::UnrepresentableCoordinate {
                        format: "Gerber",
                        field: "contour",
                        ..
                    })
                ),
                "{result:?}"
            );
        }
    }
}

/// A short bevel disappears on the final grid. Retain one closed square.
#[test]
fn gerber_remove_adjacent_grid_duplicates() {
    let region = curve::polygon(
        &[[0., 0.], [1.75, 0.], [2., 0.25], [2., 2.], [0., 2.]]
            .map(|p| p.map(|x| Real::try_from(x).unwrap())),
        GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .unwrap();
    for policy in POLICIES {
        let text = encoded(&region, options(1, 0, ZeroOmission::Leading), policy);
        assert_eq!(text.matches("D02*").count(), 1);
        assert_eq!(text.matches("D01*").count(), 4, "{text}");
        assert_eq!(
            import_gerber(text.as_bytes())
                .unwrap()
                .0
                .filled_area()
                .unwrap(),
            Some(4.into())
        );
    }
}

/// The largest legal field accepts its last positive step. Empty input and
/// relative encoding still fail before any command stream can be published.
#[test]
fn gerber_grid_boundaries() {
    let region = curve::rectangle(
        Real::try_from(999_999.999_999).unwrap(),
        1,
        GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .unwrap();
    let format = options(6, 6, ZeroOmission::Leading);
    for policy in POLICIES {
        assert!(encoded(&region, format, policy).contains("X999999999999Y0D0"));
        let mut relative = format;
        relative.coordinate_format.coordinate_mode = CoordinateMode::Incremental;
        assert!(matches!(
            export_gerber_with_options_and_context(&region, relative, policy),
            Err(IoError::Unsupported {
                format: "Gerber",
                ..
            })
        ));
        assert!(matches!(
            export_gerber_with_options_and_context(&CurveRegion2::empty(), format, policy),
            Err(IoError::Geometry {
                format: "Gerber",
                ..
            })
        ));
    }
}

/// A finite exact span can overflow the binary64 sampling boundary before
/// field checks. Keep that native failure distinct from grid overflow.
#[test]
fn gerber_native_projection_failure() {
    use csgrs::errors::ValidationError;
    use hypercurve::{CurveError, CurveOperation2, ExactCurveError};

    let region =
        curve::rectangle("1e400".parse::<Real>().unwrap(), 1, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
    for policy in POLICIES {
        let error =
            export_gerber_with_options_and_context(&region, Default::default(), policy)
                .unwrap_err();
        assert!(
            matches!(
                error,
                IoError::Construction {
                    format: "Gerber",
                    line: None,
                    source: ValidationError::ExactCurve(ExactCurveError::Invalid {
                        operation: CurveOperation2::Evaluation,
                        family: None,
                        cause: CurveError::NonFiniteProjectionPoint,
                    }),
                }
            ),
            "{error:?}"
        );
    }
}
