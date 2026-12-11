//! Scalar literal and polynomial-domain checks for emitted preview functions.

use hyperlimit::Point3;
use hyperreal::Real;
use hypersdf::{Sdf, SdfCoordinate, SdfExpr, SdfSamplingPrecision};

/// A finite nonzero projected constant must survive GLSL literal formatting.
#[test]
fn preview_literals_retain_the_requested_float_value() {
    let tiny = Real::from(2).powi_i64(-40).unwrap();
    let between = Real::one() + Real::from(2).powi_i64(-30).unwrap();
    for value in [tiny.clone(), -tiny, between] {
        for precision in [SdfSamplingPrecision::F32, SdfSamplingPrecision::F64] {
            let shader = Sdf::new(SdfExpr::constant(value.clone()))
                .export_glsl_preview("field", precision)
                .source
                .unwrap();
            let literal = shader
                .split("return ")
                .nth(1)
                .unwrap()
                .split(';')
                .next()
                .unwrap();
            let projected = match precision {
                SdfSamplingPrecision::F32 => f64::from(value.to_f32_lossy().unwrap()),
                SdfSamplingPrecision::F64 => value.to_f64_lossy().unwrap(),
            };
            assert_eq!(literal.parse::<f64>().unwrap(), projected);
        }
    }
}

/// At (0,0,-1) the axial displacement and the spindle torus polynomial's
/// unsquared sum are both negative. GLSL pow requires a nonnegative base.
#[test]
fn torus_shader_squares_signed_terms() {
    let field = Sdf::new(SdfExpr::torus(
        SdfCoordinate::Z,
        Point3::new(0.into(), 0.into(), 0.into()),
        1.into(),
        4.into(),
    ));
    let query = Point3::new(0.into(), 0.into(), (-1).into());
    assert_eq!(field.evaluate_point(&query).unwrap(), Real::from(4));
    let source = field
        .export_glsl_preview("field", SdfSamplingPrecision::F32)
        .source
        .unwrap();
    // Squaring a signed field term by multiplication is defined on both sides.
    assert!(!source.contains("pow("), "{source}");
    assert!(source.contains("p.z - 0.0"));
}

/// The same constant can fail binary32 lowering and still emit a binary64
/// host literal. In both modes the generated function uses GLSL float.
#[test]
fn shader_constant_range_follows_the_requested_host_projection() {
    let field = Sdf::new(SdfExpr::constant(Real::from(2).powi_i64(200).unwrap()));
    let narrow = field.export_glsl_preview("field", SdfSamplingPrecision::F32);
    assert_eq!(narrow.non_finite_constant_count, 1);
    assert!(narrow.source.is_none());
    let wide = field.export_glsl_preview("field", SdfSamplingPrecision::F64);
    assert!(wide.is_complete());
    assert_eq!(
        wide.topology_status,
        hypersdf::SdfSampleTopologyStatus::PreviewOnly
    );
    let text = wide.source.unwrap();
    assert!(text.starts_with("float field(vec3 p)"));
    assert!(text.contains(&format!("return {:?};", 2_f64.powi(200))));
}
