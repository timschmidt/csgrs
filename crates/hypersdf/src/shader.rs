//! Preview shader export reports.
//!
//! Shader export is an adapter, not exact geometry. The generated GLSL-like
//! source lowers exact `Real` constants into primitive floats and preserves
//! only preview/evaluation intent. Sphere tracing and shader SDF practice are
//! useful display routes, but topology still replays through exact Hyper
//! predicates.

use hyperreal::Real;

use crate::expr::{SdfCoordinate, SdfExpr};
use crate::primitive::SdfPrimitive;
use crate::sampling::{SdfSampleTopologyStatus, SdfSamplingPrecision};
use crate::status::SdfMetricStatus;
use crate::transform::SdfTransform;

/// Shader language requested by a preview export.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfShaderLanguage {
    /// GLSL-compatible scalar function over `vec3 p`.
    Glsl,
}

/// Report returned by shader export.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfShaderExportReport {
    /// Target shader language.
    pub language: SdfShaderLanguage,
    /// Host precision used to project constants. Both options emit a GLSL
    /// `float` function over `vec3`. The shader target controls execution precision.
    pub precision: SdfSamplingPrecision,
    /// Metric claim of the source expression before shader lowering.
    pub metric_status: SdfMetricStatus,
    /// Whether the generated source may be consumed as topology evidence.
    pub topology_status: SdfSampleTopologyStatus,
    /// Failed host projections encountered while emitting the body. A failed
    /// operand stops emission before later operands are visited.
    pub non_finite_constant_count: usize,
    /// Export diagnostics, including a function name with invalid ASCII spelling.
    pub unsupported_nodes: Vec<String>,
    /// Function text after lexical name validation and successful body emission.
    /// The caller compiles and links it in the target shader environment.
    pub source: Option<String>,
}

impl SdfShaderExportReport {
    /// Returns whether complete preview shader source was emitted.
    pub fn is_complete(&self) -> bool {
        self.source.is_some()
            && self.non_finite_constant_count == 0
            && self.unsupported_nodes.is_empty()
    }
}

/// Emit a scalar function after checking the name’s lexical form and projecting its
/// constants. Completion records source generation for preview use.
pub(crate) fn export_expr_glsl_preview(
    expr: &SdfExpr,
    function_name: &str,
    precision: SdfSamplingPrecision,
    metric_status: SdfMetricStatus,
) -> SdfShaderExportReport {
    let mut context = ShaderExportContext {
        precision,
        non_finite_constant_count: 0,
        unsupported_nodes: Vec::new(),
    };

    let valid_name = valid_glsl_identifier(function_name);
    if !valid_name {
        context.unsupported_nodes.push(format!(
            "invalid GLSL function identifier `{function_name}`"
        ));
    }

    let body = emit_expr(expr, "p", &mut context);
    let source = if valid_name
        && context.non_finite_constant_count == 0
        && context.unsupported_nodes.is_empty()
    {
        body.map(|body| format!("float {function_name}(vec3 p) {{\n    return {body};\n}}\n"))
    } else {
        None
    };

    SdfShaderExportReport {
        language: SdfShaderLanguage::Glsl,
        precision,
        metric_status,
        topology_status: SdfSampleTopologyStatus::PreviewOnly,
        non_finite_constant_count: context.non_finite_constant_count,
        unsupported_nodes: context.unsupported_nodes,
        source,
    }
}

/// Accumulate diagnostics while recursively lowering one preview function.
struct ShaderExportContext {
    /// Host projection used for each literal.
    precision: SdfSamplingPrecision,
    /// Failed finite projections encountered before emission stops.
    non_finite_constant_count: usize,
    /// Diagnostics accumulated while constructing the function.
    unsupported_nodes: Vec<String>,
}

/// Recursively emit field arithmetic, CSG selection and inverse-coordinate substitution at
/// the supplied point expression.
fn emit_expr(
    expr: &SdfExpr,
    point_name: &str,
    context: &mut ShaderExportContext,
) -> Option<String> {
    match expr {
        SdfExpr::Constant(value) => emit_real(value, context),
        SdfExpr::Coordinate(axis) => Some(format!(
            "{point_name}.{}",
            match axis {
                SdfCoordinate::X => "x",
                SdfCoordinate::Y => "y",
                SdfCoordinate::Z => "z",
            }
        )),
        SdfExpr::Linear {
            coefficients,
            offset,
        } => Some(format!(
            "dot({}, {}) + {}",
            emit_lattice_vec3(coefficients, context)?,
            point_name,
            emit_real(offset, context)?
        )),
        SdfExpr::Primitive(primitive) => emit_primitive(primitive, point_name, context),
        SdfExpr::Union(left, right) => Some(format!(
            "min({}, {})",
            emit_expr(left, point_name, context)?,
            emit_expr(right, point_name, context)?
        )),
        SdfExpr::Intersection(left, right) => Some(format!(
            "max({}, {})",
            emit_expr(left, point_name, context)?,
            emit_expr(right, point_name, context)?
        )),
        SdfExpr::Add(left, right) => Some(format!(
            "({}) + ({})",
            emit_expr(left, point_name, context)?,
            emit_expr(right, point_name, context)?
        )),
        SdfExpr::Sub(left, right) => Some(format!(
            "({}) - ({})",
            emit_expr(left, point_name, context)?,
            emit_expr(right, point_name, context)?
        )),
        SdfExpr::Mul(left, right) => Some(format!(
            "({}) * ({})",
            emit_expr(left, point_name, context)?,
            emit_expr(right, point_name, context)?
        )),
        SdfExpr::Abs(inner) => Some(format!("abs({})", emit_expr(inner, point_name, context)?)),
        SdfExpr::Sqrt(inner) => Some(format!("sqrt({})", emit_expr(inner, point_name, context)?)),
        SdfExpr::Sin(inner) => Some(format!("sin({})", emit_expr(inner, point_name, context)?)),
        SdfExpr::Cos(inner) => Some(format!("cos({})", emit_expr(inner, point_name, context)?)),
        SdfExpr::Tan(inner) => Some(format!("tan({})", emit_expr(inner, point_name, context)?)),
        SdfExpr::Complement(inner) => {
            Some(format!("-({})", emit_expr(inner, point_name, context)?))
        }
        SdfExpr::Offset { child, amount } => Some(format!(
            "({}) - {}",
            emit_expr(child, point_name, context)?,
            emit_real(amount, context)?
        )),
        SdfExpr::Transform { child, transform } => match transform {
            SdfTransform::Translation { offset } => Some(format!(
                "({})",
                emit_expr(
                    child,
                    &format!("({point_name} - {})", emit_vec3(offset, context)?),
                    context
                )?
            )),
            SdfTransform::Affine { inverse, .. } => Some(format!(
                "({})",
                emit_expr(
                    child,
                    &format!("({})", emit_affine_point(inverse, point_name, context)?),
                    context
                )?
            )),
        },
    }
}

/// Emit each native primitive’s sign-equivalent field using lowered coordinates and
/// parameters.
fn emit_primitive(
    primitive: &SdfPrimitive,
    point_name: &str,
    context: &mut ShaderExportContext,
) -> Option<String> {
    match primitive {
        SdfPrimitive::Plane { plane } => Some(format!(
            "dot({}, {}) + {}",
            emit_vec3(&plane.normal, context)?,
            point_name,
            emit_real(&plane.offset, context)?
        )),
        SdfPrimitive::Sphere {
            center,
            radius_squared,
        } => Some(format!(
            "dot({p} - {c}, {p} - {c}) - {r2}",
            p = point_name,
            c = emit_vec3(center, context)?,
            r2 = emit_real(radius_squared, context)?
        )),
        SdfPrimitive::Aabb { min, max } => emit_box(point_name, min, max, None, context),
        SdfPrimitive::RoundedAabb {
            min,
            max,
            radius_squared,
        } => emit_box(point_name, min, max, Some(radius_squared), context),
        SdfPrimitive::Cylinder {
            axis,
            center,
            radius_squared,
            half_height,
        } => {
            let (a, b, ca, cb, axis_component, center_axis) = match axis {
                SdfCoordinate::X => ("y", "z", &center.y, &center.z, "x", &center.x),
                SdfCoordinate::Y => ("x", "z", &center.x, &center.z, "y", &center.y),
                SdfCoordinate::Z => ("x", "y", &center.x, &center.y, "z", &center.z),
            };
            Some(format!(
                "max(dot(vec2({p}.{a} - {ca}, {p}.{b} - {cb}), vec2({p}.{a} - {ca}, {p}.{b} - {cb})) - {r2}, abs({p}.{axis_component} - {center_axis}) - {half_height})",
                p = point_name,
                ca = emit_real(ca, context)?,
                cb = emit_real(cb, context)?,
                r2 = emit_real(radius_squared, context)?,
                center_axis = emit_real(center_axis, context)?,
                half_height = emit_real(half_height, context)?,
            ))
        }
        SdfPrimitive::Capsule {
            axis,
            center,
            radius_squared,
            half_length,
        } => {
            let (a, b, ca, cb, axis_component, center_axis) = match axis {
                SdfCoordinate::X => ("y", "z", &center.y, &center.z, "x", &center.x),
                SdfCoordinate::Y => ("x", "z", &center.x, &center.z, "y", &center.y),
                SdfCoordinate::Z => ("x", "y", &center.x, &center.y, "z", &center.z),
            };
            Some(format!(
                "dot(vec2({p}.{a} - {ca}, {p}.{b} - {cb}), vec2({p}.{a} - {ca}, {p}.{b} - {cb})) + pow(max(abs({p}.{axis_component} - {center_axis}) - {half_length}, 0.0), 2.0) - {r2}",
                p = point_name,
                ca = emit_real(ca, context)?,
                cb = emit_real(cb, context)?,
                center_axis = emit_real(center_axis, context)?,
                half_length = emit_real(half_length, context)?,
                r2 = emit_real(radius_squared, context)?,
            ))
        }
        SdfPrimitive::Torus {
            axis,
            center,
            major_radius_squared,
            minor_radius_squared,
        } => {
            let (a, b, ca, cb, axis_component, center_axis) = match axis {
                SdfCoordinate::X => ("y", "z", &center.y, &center.z, "x", &center.x),
                SdfCoordinate::Y => ("x", "z", &center.x, &center.z, "y", &center.y),
                SdfCoordinate::Z => ("x", "y", &center.x, &center.y, "z", &center.z),
            };
            let ca = emit_real(ca, context)?;
            let cb = emit_real(cb, context)?;
            let center_axis = emit_real(center_axis, context)?;
            let major_r2 = emit_real(major_radius_squared, context)?;
            let minor_r2 = emit_real(minor_radius_squared, context)?;
            let radial = format!("vec2({point_name}.{a} - {ca}, {point_name}.{b} - {cb})");
            let rho2 = format!("dot({radial}, {radial})");
            let axial = format!("({point_name}.{axis_component} - {center_axis})");
            let q = format!("({rho2} + {axial} * {axial} + {major_r2} - {minor_r2})");
            Some(format!("{q} * {q} - 4.0 * {major_r2} * {rho2}"))
        }
        SdfPrimitive::Slab { plane, half_width } => Some(format!(
            "abs(dot({}, {}) + {}) - {}",
            emit_vec3(&plane.normal, context)?,
            point_name,
            emit_real(&plane.offset, context)?,
            emit_real(half_width, context)?
        )),
    }
}

/// Emit the maximum face residual for a box, or the two branches of the
/// rounded-box field. Order the lowered constants on each axis so the shader
/// uses the same opposite-corner convention as native point evaluation.
fn emit_box(
    p: &str,
    first: &hyperlimit::Point3,
    second: &hyperlimit::Point3,
    radius_squared: Option<&Real>,
    context: &mut ShaderExportContext,
) -> Option<String> {
    let mut axis = |a: &Real, b: &Real| {
        let a = lower_real(a, context)?;
        let b = lower_real(b, context)?;
        Some((format_float(a.min(b)), format_float(a.max(b))))
    };
    let (lx, hx) = axis(&first.x, &second.x)?;
    let (ly, hy) = axis(&first.y, &second.y)?;
    let (lz, hz) = axis(&first.z, &second.z)?;
    let core = format!(
        "max(max(max({lx} - {p}.x, {p}.x - {hx}), max({ly} - {p}.y, {p}.y - {hy})), max({lz} - {p}.z, {p}.z - {hz}))"
    );
    let Some(radius_squared) = radius_squared else {
        return Some(core);
    };
    let r2 = emit_real(radius_squared, context)?;
    let delta =
        format!("max(max(vec3({lx}, {ly}, {lz}) - {p}, {p} - vec3({hx}, {hy}, {hz})), vec3(0.0))");
    Some(format!(
        "(({core}) <= 0.0 ? ({core}) - {r2} : dot({delta}, {delta}) - {r2})"
    ))
}

/// Lower three point coordinates in x, y, z order for a GLSL vector literal.
fn emit_vec3(point: &hyperlimit::Point3, context: &mut ShaderExportContext) -> Option<String> {
    Some(format!(
        "vec3({}, {}, {})",
        emit_real(&point.x, context)?,
        emit_real(&point.y, context)?,
        emit_real(&point.z, context)?
    ))
}

/// Lower the three retained linear coefficients in storage order.
fn emit_lattice_vec3(
    vector: &hyperlattice::Vector3,
    context: &mut ShaderExportContext,
) -> Option<String> {
    Some(format!(
        "vec3({}, {}, {})",
        emit_real(&vector.0[0], context)?,
        emit_real(&vector.0[1], context)?,
        emit_real(&vector.0[2], context)?
    ))
}

/// Apply the first three rows of the retained inverse affine matrix to a shader point.
fn emit_affine_point(
    matrix: &hyperlattice::Matrix4,
    point_name: &str,
    context: &mut ShaderExportContext,
) -> Option<String> {
    let row = |row: usize, context: &mut ShaderExportContext| {
        Some(format!(
            "dot(vec3({}, {}, {}), {}) + {}",
            emit_real(&matrix.0[row][0], context)?,
            emit_real(&matrix.0[row][1], context)?,
            emit_real(&matrix.0[row][2], context)?,
            point_name,
            emit_real(&matrix.0[row][3], context)?
        ))
    };
    Some(format!(
        "vec3({}, {}, {})",
        row(0, context)?,
        row(1, context)?,
        row(2, context)?
    ))
}

/// Format a finite preview projection as a scalar shader literal.
fn emit_real(value: &Real, context: &mut ShaderExportContext) -> Option<String> {
    lower_real(value, context).map(format_float)
}

/// Lower once at the requested host precision and count a failed projection.
fn lower_real(value: &Real, context: &mut ShaderExportContext) -> Option<f64> {
    let lowered = match context.precision {
        SdfSamplingPrecision::F32 => value.to_f32_lossy().map(f64::from),
        SdfSamplingPrecision::F64 => value.to_f64_lossy(),
    };
    let Some(value) = lowered else {
        context.non_finite_constant_count += 1;
        return None;
    };
    Some(value)
}

/// Use a round-tripping floating literal, including exponential notation for
/// small magnitudes and a decimal point for whole numbers without an exponent.
fn format_float(value: f64) -> String {
    format!("{value:?}")
}

/// Check the ASCII identifier spelling accepted by the exporter. The caller supplies a name
/// available in its target shader.
fn valid_glsl_identifier(name: &str) -> bool {
    let mut chars = name.chars();
    let Some(first) = chars.next() else {
        return false;
    };
    (first == '_' || first.is_ascii_alphabetic())
        && chars.all(|ch| ch == '_' || ch.is_ascii_alphanumeric())
}
