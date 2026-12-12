//! Structural facts for retained SDF expressions.
//!
//! Facts are scheduling metadata, not topology certificates. They preserve
//! exact-set/common-scale opportunities for later kernels while classification
//! continues to return predicate reports, keeping geometric object packages
//! separate from arithmetic packages.

use hyperreal::{Real, RealExactSetFacts};

use crate::expr::SdfExpr;
use crate::primitive::SdfPrimitive;
use crate::status::{SdfDomainStatus, SdfGradientStatus, SdfLipschitzStatus, SdfMetricStatus};

/// Structural facts for an SDF expression.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfFacts {
    /// Number of node occurrences, counting each appearance of a repeated subtree.
    pub node_count: usize,
    /// Number of analytic primitive nodes.
    pub primitive_count: usize,
    /// Number of transform nodes.
    pub transform_count: usize,
    /// Structural snapshot of all retained parameter occurrences, including
    /// the forward and inverse matrix entries of each affine transform.
    pub parameter_exact: RealExactSetFacts,
    /// Metric claim implied by expression structure.
    pub metric_status: SdfMetricStatus,
    /// Combined strict primitive-parameter status. Square root and tangent
    /// add a query-dependent domain requirement. Transform nodes inherit
    /// their child’s status without validating a caller-supplied matrix pair.
    pub domain_status: SdfDomainStatus,
    /// Structural gradient classification, preserved through affine coordinate
    /// changes. A piecewise field still requires a supported rule at the query.
    pub gradient_status: SdfGradientStatus,
    /// Lipschitz evidence exposed by expression structure.
    pub lipschitz_status: SdfLipschitzStatus,
    /// True for a nonempty parameter list when every occurrence exposes a
    /// native rational directly, without symbolic normalization.
    pub all_parameters_exact: bool,
    /// True for a nonempty list of native rationals with power-of-two
    /// denominators. Their exponents may differ.
    pub has_dyadic_schedule: bool,
    /// True for a nonempty list of native rationals with equal reduced
    /// denominators. Computing a common multiple is a separate operation.
    pub has_shared_denominator_schedule: bool,
}

impl SdfFacts {
    /// Count expression nodes and collect borrowed parameter occurrences, then
    /// inspect domain, gradient, Lipschitz and metric structure. A local bound
    /// or derivative still requires a query at the requested point or cell.
    /// Traversals recurse on expression depth. The parameter table grows with
    /// the number of scalar occurrences and has no caller-supplied work or
    /// storage limit.
    pub fn from_expr(expr: &SdfExpr) -> Self {
        let mut params = Vec::new();
        let mut counts = FactCounts::default();
        collect_expr(expr, &mut params, &mut counts);
        let parameter_exact = Real::exact_set_facts(params.iter().copied());
        let domain_status = domain_status_expr(expr);
        let gradient_status = gradient_status_expr(expr);
        let lipschitz_status = lipschitz_status_expr(expr);
        Self {
            node_count: counts.node_count,
            primitive_count: counts.primitive_count,
            transform_count: counts.transform_count,
            all_parameters_exact: parameter_exact.all_exact_rational,
            has_dyadic_schedule: parameter_exact.has_dyadic_schedule(),
            has_shared_denominator_schedule: parameter_exact.has_shared_denominator_schedule(),
            parameter_exact,
            metric_status: expr.metric_status(),
            domain_status,
            gradient_status,
            lipschitz_status,
        }
    }
}

/// Occurrence counts accumulated in a single traversal of the expression tree.
#[derive(Default)]
struct FactCounts {
    /// Number of nodes visited, including repeated occurrences.
    node_count: usize,
    /// Native primitive leaves encountered.
    primitive_count: usize,
    /// Transform wrappers encountered.
    transform_count: usize,
}

/// Visit children in authored order, including both matrices of retained affine transforms.
fn collect_expr<'a>(expr: &'a SdfExpr, params: &mut Vec<&'a Real>, counts: &mut FactCounts) {
    counts.node_count += 1;
    match expr {
        SdfExpr::Constant(value) => params.push(value),
        SdfExpr::Coordinate(_) => {}
        SdfExpr::Linear {
            coefficients,
            offset,
        } => {
            params.extend([
                &coefficients.0[0],
                &coefficients.0[1],
                &coefficients.0[2],
                offset,
            ]);
        }
        SdfExpr::Primitive(primitive) => {
            counts.primitive_count += 1;
            collect_primitive(primitive, params);
        }
        SdfExpr::Union(left, right)
        | SdfExpr::Intersection(left, right)
        | SdfExpr::Add(left, right)
        | SdfExpr::Sub(left, right)
        | SdfExpr::Mul(left, right) => {
            collect_expr(left, params, counts);
            collect_expr(right, params, counts);
        }
        SdfExpr::Abs(inner)
        | SdfExpr::Sqrt(inner)
        | SdfExpr::Sin(inner)
        | SdfExpr::Cos(inner)
        | SdfExpr::Tan(inner) => collect_expr(inner, params, counts),
        SdfExpr::Complement(inner) => collect_expr(inner, params, counts),
        SdfExpr::Offset { child, amount } => {
            params.push(amount);
            collect_expr(child, params, counts);
        }
        SdfExpr::Transform { child, transform } => {
            counts.transform_count += 1;
            params.extend(transform.parameters());
            collect_expr(child, params, counts);
        }
    }
}

/// Borrow all real-valued primitive parameters for exact-set scheduling. Coordinate
/// axis tags are discrete choices and contribute no scalar parameters.
fn collect_primitive<'a>(primitive: &'a SdfPrimitive, params: &mut Vec<&'a Real>) {
    match primitive {
        SdfPrimitive::Plane { plane } => {
            params.extend([
                &plane.normal.x,
                &plane.normal.y,
                &plane.normal.z,
                &plane.offset,
            ]);
        }
        SdfPrimitive::Sphere {
            center,
            radius_squared,
        } => {
            params.extend([&center.x, &center.y, &center.z, radius_squared]);
        }
        SdfPrimitive::Aabb { min, max } => {
            params.extend([&min.x, &min.y, &min.z, &max.x, &max.y, &max.z]);
        }
        SdfPrimitive::RoundedAabb {
            min,
            max,
            radius_squared,
        } => {
            params.extend([
                &min.x,
                &min.y,
                &min.z,
                &max.x,
                &max.y,
                &max.z,
                radius_squared,
            ]);
        }
        SdfPrimitive::Cylinder {
            center,
            radius_squared,
            half_height,
            ..
        } => {
            params.extend([&center.x, &center.y, &center.z, radius_squared, half_height]);
        }
        SdfPrimitive::Capsule {
            center,
            radius_squared,
            half_length,
            ..
        } => {
            params.extend([&center.x, &center.y, &center.z, radius_squared, half_length]);
        }
        SdfPrimitive::Torus {
            center,
            major_radius_squared,
            minor_radius_squared,
            ..
        } => {
            params.extend([
                &center.x,
                &center.y,
                &center.z,
                major_radius_squared,
                minor_radius_squared,
            ]);
        }
        SdfPrimitive::Slab { plane, half_width } => {
            params.extend([
                &plane.normal.x,
                &plane.normal.y,
                &plane.normal.z,
                &plane.offset,
                half_width,
            ]);
        }
    }
}

/// Combine primitive dimension checks through the expression tree. Square roots
/// and tangents may have additional point-dependent restrictions.
fn domain_status_expr(expr: &SdfExpr) -> SdfDomainStatus {
    match expr {
        SdfExpr::Constant(_) | SdfExpr::Coordinate(_) | SdfExpr::Linear { .. } => {
            SdfDomainStatus::Valid
        }
        SdfExpr::Primitive(primitive) => domain_status_primitive(primitive),
        SdfExpr::Union(left, right)
        | SdfExpr::Intersection(left, right)
        | SdfExpr::Add(left, right)
        | SdfExpr::Sub(left, right)
        | SdfExpr::Mul(left, right) => domain_status_expr(left).combine(domain_status_expr(right)),
        SdfExpr::Abs(inner) | SdfExpr::Complement(inner) | SdfExpr::Offset { child: inner, .. } => {
            domain_status_expr(inner)
        }
        SdfExpr::Sqrt(inner) | SdfExpr::Tan(inner) => {
            domain_status_expr(inner).combine(SdfDomainStatus::Unknown)
        }
        SdfExpr::Sin(inner) | SdfExpr::Cos(inner) => domain_status_expr(inner),
        SdfExpr::Transform { child, .. } => domain_status_expr(child),
    }
}

/// Map strict dimension checks to the cached validity label. Point and cell
/// consumers perform their own domain checks for query evidence.
fn domain_status_primitive(primitive: &SdfPrimitive) -> SdfDomainStatus {
    match primitive {
        SdfPrimitive::Sphere { radius_squared, .. } => {
            match crate::primitive::radius_squared_domain(radius_squared) {
                hyperlimit::PredicateOutcome::Decided { value: true, .. } => SdfDomainStatus::Valid,
                hyperlimit::PredicateOutcome::Decided { value: false, .. } => {
                    SdfDomainStatus::Invalid
                }
                hyperlimit::PredicateOutcome::Unknown { .. } => SdfDomainStatus::Unknown,
            }
        }
        SdfPrimitive::RoundedAabb { radius_squared, .. } => {
            match crate::primitive::rounded_aabb_domain(radius_squared) {
                hyperlimit::PredicateOutcome::Decided { value: true, .. } => SdfDomainStatus::Valid,
                hyperlimit::PredicateOutcome::Decided { value: false, .. } => {
                    SdfDomainStatus::Invalid
                }
                hyperlimit::PredicateOutcome::Unknown { .. } => SdfDomainStatus::Unknown,
            }
        }
        SdfPrimitive::Cylinder {
            radius_squared,
            half_height,
            ..
        } => match crate::primitive::cylinder_domain(radius_squared, half_height) {
            hyperlimit::PredicateOutcome::Decided { value: true, .. } => SdfDomainStatus::Valid,
            hyperlimit::PredicateOutcome::Decided { value: false, .. } => SdfDomainStatus::Invalid,
            hyperlimit::PredicateOutcome::Unknown { .. } => SdfDomainStatus::Unknown,
        },
        SdfPrimitive::Capsule {
            radius_squared,
            half_length,
            ..
        } => match crate::primitive::capsule_domain(radius_squared, half_length) {
            hyperlimit::PredicateOutcome::Decided { value: true, .. } => SdfDomainStatus::Valid,
            hyperlimit::PredicateOutcome::Decided { value: false, .. } => SdfDomainStatus::Invalid,
            hyperlimit::PredicateOutcome::Unknown { .. } => SdfDomainStatus::Unknown,
        },
        SdfPrimitive::Torus {
            major_radius_squared,
            minor_radius_squared,
            ..
        } => match crate::primitive::torus_domain(major_radius_squared, minor_radius_squared) {
            hyperlimit::PredicateOutcome::Decided { value: true, .. } => SdfDomainStatus::Valid,
            hyperlimit::PredicateOutcome::Decided { value: false, .. } => SdfDomainStatus::Invalid,
            hyperlimit::PredicateOutcome::Unknown { .. } => SdfDomainStatus::Unknown,
        },
        SdfPrimitive::Slab { half_width, .. } => {
            match crate::primitive::half_width_domain(half_width) {
                hyperlimit::PredicateOutcome::Decided { value: true, .. } => SdfDomainStatus::Valid,
                hyperlimit::PredicateOutcome::Decided { value: false, .. } => {
                    SdfDomainStatus::Invalid
                }
                hyperlimit::PredicateOutcome::Unknown { .. } => SdfDomainStatus::Unknown,
            }
        }
        SdfPrimitive::Plane { .. } | SdfPrimitive::Aabb { .. } => SdfDomainStatus::Valid,
    }
}

/// Classify differential structure, including piecewise formulas whose derivative
/// may be unavailable at a specific point or in the current implementation.
fn gradient_status_expr(expr: &SdfExpr) -> SdfGradientStatus {
    match expr {
        SdfExpr::Constant(_) | SdfExpr::Coordinate(_) | SdfExpr::Linear { .. } => {
            SdfGradientStatus::ExactSymbolic
        }
        SdfExpr::Primitive(primitive) => gradient_status_primitive(primitive),
        SdfExpr::Union(left, right)
        | SdfExpr::Intersection(left, right)
        | SdfExpr::Add(left, right)
        | SdfExpr::Sub(left, right) => {
            gradient_status_expr(left).csg_pair(gradient_status_expr(right))
        }
        SdfExpr::Mul(_, _) | SdfExpr::Abs(_) | SdfExpr::Sqrt(_) | SdfExpr::Tan(_) => {
            SdfGradientStatus::PiecewiseExact
        }
        SdfExpr::Sin(inner)
        | SdfExpr::Cos(inner)
        | SdfExpr::Complement(inner)
        | SdfExpr::Offset { child: inner, .. } => gradient_status_expr(inner),
        SdfExpr::Transform { child, transform } => {
            transform.gradient_status(gradient_status_expr(child))
        }
    }
}

/// Separate globally defined formulas on admitted domains from fields whose
/// derivatives require selecting a smooth branch at the query point.
fn gradient_status_primitive(primitive: &SdfPrimitive) -> SdfGradientStatus {
    match primitive {
        SdfPrimitive::Plane { .. }
        | SdfPrimitive::Sphere { .. }
        | SdfPrimitive::Torus { .. }
        | SdfPrimitive::Capsule { .. } => SdfGradientStatus::ExactSymbolic,
        SdfPrimitive::Aabb { .. }
        | SdfPrimitive::RoundedAabb { .. }
        | SdfPrimitive::Cylinder { .. }
        | SdfPrimitive::Slab { .. } => SdfGradientStatus::PiecewiseExact,
    }
}

/// Propagate structural bound availability through operators and transform wrappers.
fn lipschitz_status_expr(expr: &SdfExpr) -> SdfLipschitzStatus {
    match expr {
        SdfExpr::Constant(_) | SdfExpr::Coordinate(_) => SdfLipschitzStatus::GlobalExact,
        SdfExpr::Linear { .. } => SdfLipschitzStatus::LocalOnly,
        SdfExpr::Primitive(primitive) => lipschitz_status_primitive(primitive),
        SdfExpr::Union(left, right)
        | SdfExpr::Intersection(left, right)
        | SdfExpr::Add(left, right)
        | SdfExpr::Sub(left, right) => {
            lipschitz_status_expr(left).csg_pair(lipschitz_status_expr(right))
        }
        SdfExpr::Mul(_, _)
        | SdfExpr::Abs(_)
        | SdfExpr::Sqrt(_)
        | SdfExpr::Sin(_)
        | SdfExpr::Cos(_)
        | SdfExpr::Tan(_) => SdfLipschitzStatus::LocalOnly,
        SdfExpr::Complement(inner) | SdfExpr::Offset { child: inner, .. } => {
            lipschitz_status_expr(inner)
        }
        SdfExpr::Transform { child, transform } => {
            transform.lipschitz_status(lipschitz_status_expr(child))
        }
    }
}

/// Return the primitive scheduling class. Bounds over a specific query cell
/// depend on supported formulas and admitted dimensions.
fn lipschitz_status_primitive(primitive: &SdfPrimitive) -> SdfLipschitzStatus {
    match primitive {
        SdfPrimitive::Aabb { .. } | SdfPrimitive::Slab { .. } => SdfLipschitzStatus::GlobalExact,
        SdfPrimitive::Sphere { .. }
        | SdfPrimitive::RoundedAabb { .. }
        | SdfPrimitive::Cylinder { .. }
        | SdfPrimitive::Capsule { .. }
        | SdfPrimitive::Torus { .. } => SdfLipschitzStatus::LocalOnly,
        SdfPrimitive::Plane { .. } => SdfLipschitzStatus::Unknown,
    }
}
