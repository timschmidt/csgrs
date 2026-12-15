//! Retained Hyper fixtures for every operation in the paired benchmark catalog.
//!
//! The allocator-instrumented executable uses these fixtures together with
//! [`crate::PreparedBenchmark`]. Keeping the IDs explicit makes memory coverage
//! mechanically checkable against the current 160-case latency catalog.

use std::cmp::Ordering;
use std::hint::black_box;

use hyperlattice::{Complex, Matrix3, Matrix4, Vector2, Vector3, Vector4};
use hyperlimit::{
    Plane3, PredicatePolicy, incircle2, orient2, orient2d_value, orient3, point_plane_value,
};
use hypermesh::MeshContext;
use hyperreal::{Rational, Real, RealSign};
use hypersolve::{
    BivariatePolynomial, CurveIntersectionResultantConfig, CurveResultantParameter,
    resultant_bivariate_polynomial_system, resultant_univariate_polynomials, square_free_part,
    subresultant_chain_univariate_polynomials,
};
use hypertri::{PointD, TriangulationContext};

use crate::{
    COMPARABLE_OPERATION_IDS, ComplexBinary, ExprBinary, ExprUnary, RationalBinary, RationalUnary,
    cubic_benchmark, curve_benchmark, mesh_benchmark, mesh_benchmark::p3, path_benchmark,
    planar_benchmark, planar_benchmark::point as p2,
};

/// Allow the −512 terminal where supported. Individual outcomes can carry weaker
/// certainty than an exact result, so running a fixture alone proves no accuracy claim.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;
/// Use the same predicate policy when assembling the six-point Delaunay complex.
const TRI_CONTEXT: TriangulationContext = TriangulationContext::new(POLICY);
/// Carry the selected predicate policy through mesh construction and queries.
const MESH_CONTEXT: MeshContext = MeshContext::new(POLICY);

/// Own the retained inputs behind a common call interface for allocator measurements.
type Runner = Box<dyn FnMut()>;

/// One retained Hyper input fixture and its public operation.
pub struct HyperMemoryOperation {
    /// Captured inputs live until the fixture is dropped. Each call consumes its own output.
    runner: Runner,
}

impl HyperMemoryOperation {
    /// Validate a complete catalog ID before selecting a fixture. Return an
    /// error for an unknown ID or a missing implementation. Invalid hard-coded
    /// inputs can panic while the fixture is being built.
    pub fn new(id: &str) -> Result<Self, String> {
        if !COMPARABLE_OPERATION_IDS.contains(&id) {
            return Err(format!("unknown comparable operation {id}"));
        }
        let runner = rational_runner(id)
            .or_else(|| real_runner(id))
            .or_else(|| complex_runner(id))
            .or_else(|| vector_runner(id))
            .or_else(|| matrix_runner(id))
            .or_else(|| relation_runner(id))
            .or_else(|| geometry2_runner(id))
            .or_else(|| geometry3_runner(id))
            .or_else(|| polynomial_runner(id))
            .or_else(|| bivariate_runner(id))
            .or_else(|| triangulation_runner(id))
            .or_else(|| curve_runner(id))
            .or_else(|| mesh_runner(id))
            .or_else(|| path_runner(id))
            .ok_or_else(|| format!("missing Hyper fixture for {id}"))?;
        Ok(Self { runner })
    }

    /// Invoke the closure repeatedly, dropping each output in the worker.
    /// Zero iterations do nothing. Some operations unwrap errors and others
    /// discard the outcome after observation. A finished loop therefore does
    /// not establish that every geometric computation succeeded.
    pub fn run_iterations(&mut self, iterations: u64) {
        for _ in 0..iterations {
            (self.runner)();
        }
    }
}

/// Parse a fixed fraction exactly and panic if the fixture text is invalid.
fn rational(text: &str) -> Rational {
    text.parse().expect("fixed rational fixture")
}

/// Embed a parsed rational literal in a real expression without binary64 conversion.
fn real(text: &str) -> Real {
    Real::new(rational(text))
}

/// Lift one signed integer coefficient or coordinate exactly.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Parse an unsigned byte after a family prefix and enforce the inclusive upper
/// bound. The caller validates the exact spelling against the catalog.
fn indexed_suffix(id: &str, prefix: &str, maximum: u8) -> Option<u8> {
    let suffix = id.strip_prefix(prefix)?;
    let value = suffix.parse::<u8>().ok()?;
    (value <= maximum).then_some(value)
}

/// Retain nonzero fractions for arithmetic, ordering and cloning numerator and
/// denominator. The positive absolute-value fixture takes the clone branch.
fn rational_runner(id: &str) -> Option<Runner> {
    let binary = match id {
        "rational.add" => Some(RationalBinary::Add),
        "rational.subtract" => Some(RationalBinary::Subtract),
        "rational.multiply" => Some(RationalBinary::Multiply),
        "rational.divide" => Some(RationalBinary::Divide),
        _ => None,
    };
    if let Some(operation) = binary {
        let left = rational("123456789/1000003");
        let right = rational("-987654321/1000033");
        return Some(Box::new(move || match operation {
            RationalBinary::Add => drop(black_box(&left + &right)),
            RationalBinary::Subtract => drop(black_box(&left - &right)),
            RationalBinary::Multiply => drop(black_box(&left * &right)),
            RationalBinary::Divide => drop(black_box(&left / &right)),
        }));
    }

    let unary = match id {
        "rational.negate" => Some(RationalUnary::Negate),
        "rational.absolute" => Some(RationalUnary::Absolute),
        "rational.reciprocal" => Some(RationalUnary::Reciprocal),
        _ => None,
    };
    if let Some(operation) = unary {
        let value = rational("123456789/1000003");
        return Some(Box::new(move || match operation {
            RationalUnary::Negate => drop(black_box(-&value)),
            RationalUnary::Absolute => {
                let output = if value.is_negative() {
                    -&value
                } else {
                    value.clone()
                };
                drop(black_box(output));
            }
            RationalUnary::Reciprocal => drop(black_box(value.clone().inverse().unwrap())),
        }));
    }

    match id {
        "rational.compare" => {
            let left = rational("123456789/1000003");
            let right = rational("-987654321/1000033");
            Some(Box::new(move || {
                black_box(left.partial_cmp(black_box(&right)));
            }))
        }
        "rational.parts" => {
            let value = rational("123456789/1000003");
            Some(Box::new(move || {
                black_box((value.numerator().clone(), value.denominator().clone()));
            }))
        }
        _ => None,
    }
}

/// Retain the rational arguments of symbolic operations. Unary probes use 1/3,
/// the sign probe refines its sine to −128, and rounding certifies floor or
/// ceiling of 7/3. Unexpected arithmetic errors in unwrapped calls panic.
fn real_runner(id: &str) -> Option<Runner> {
    let unary = match id {
        "real.negate" => Some(ExprUnary::Negate),
        "real.absolute" => Some(ExprUnary::Absolute),
        "real.sqrt" => Some(ExprUnary::Sqrt),
        "real.cbrt" => Some(ExprUnary::Cbrt),
        "real.root_n" => Some(ExprUnary::RootN),
        "real.exp" => Some(ExprUnary::Exp),
        "real.ln" => Some(ExprUnary::Ln),
        "real.log2" => Some(ExprUnary::Log2),
        "real.log10" => Some(ExprUnary::Log10),
        "real.sin" => Some(ExprUnary::Sin),
        "real.cos" => Some(ExprUnary::Cos),
        "real.tan" => Some(ExprUnary::Tan),
        "real.asin" => Some(ExprUnary::Asin),
        "real.acos" => Some(ExprUnary::Acos),
        "real.atan" => Some(ExprUnary::Atan),
        "real.square" => Some(ExprUnary::Square),
        "real.exp2" => Some(ExprUnary::Exp2),
        "real.exp10" => Some(ExprUnary::Exp10),
        "real.cot" => Some(ExprUnary::Cot),
        _ => None,
    };
    if let Some(operation) = unary {
        let input = real("1/3");
        return Some(Box::new(move || match operation {
            ExprUnary::Negate => drop(black_box(-input.clone())),
            ExprUnary::Absolute => drop(black_box(input.clone().abs())),
            ExprUnary::Sqrt => drop(black_box(input.clone().sqrt().unwrap())),
            ExprUnary::Cbrt => drop(black_box(input.clone().cbrt().unwrap())),
            ExprUnary::RootN => drop(black_box(input.clone().root_n(5).unwrap())),
            ExprUnary::Exp => drop(black_box(input.clone().exp().unwrap())),
            ExprUnary::Ln => drop(black_box(input.clone().ln().unwrap())),
            ExprUnary::Log2 => drop(black_box(input.clone().log2().unwrap())),
            ExprUnary::Log10 => drop(black_box(input.clone().log10().unwrap())),
            ExprUnary::Sin => drop(black_box(input.clone().sin())),
            ExprUnary::Cos => drop(black_box(input.clone().cos())),
            ExprUnary::Tan => drop(black_box(input.clone().tan().unwrap())),
            ExprUnary::Asin => drop(black_box(input.clone().asin().unwrap())),
            ExprUnary::Acos => drop(black_box(input.clone().acos().unwrap())),
            ExprUnary::Atan => drop(black_box(input.clone().atan().unwrap())),
            ExprUnary::Square => drop(black_box(input.clone().powi_i64(2).unwrap())),
            ExprUnary::Exp2 => drop(black_box(r(2).pow(input.clone()).unwrap())),
            ExprUnary::Exp10 => drop(black_box(r(10).pow(input.clone()).unwrap())),
            ExprUnary::Cot => drop(black_box(
                (input.clone().cos() / input.clone().sin()).unwrap(),
            )),
        }));
    }

    let binary = match id {
        "real.add" => Some(ExprBinary::Add),
        "real.subtract" => Some(ExprBinary::Subtract),
        "real.multiply" => Some(ExprBinary::Multiply),
        "real.divide" => Some(ExprBinary::Divide),
        "real.powi" => Some(ExprBinary::IntegerPower),
        _ => None,
    };
    if let Some(operation) = binary {
        let left = real("7/3");
        let right = real("5/11");
        return Some(Box::new(move || match operation {
            ExprBinary::Add => drop(black_box(left.clone() + right.clone())),
            ExprBinary::Subtract => drop(black_box(left.clone() - right.clone())),
            ExprBinary::Multiply => drop(black_box(left.clone() * right.clone())),
            ExprBinary::Divide => drop(black_box((left.clone() / right.clone()).unwrap())),
            ExprBinary::IntegerPower => drop(black_box(left.clone().powi_i64(7).unwrap())),
        }));
    }

    match id {
        "real.pi" => Some(Box::new(|| drop(black_box(Real::pi())))),
        "real.e" => Some(Box::new(|| drop(black_box(Real::e())))),
        "real.sin_sign" => {
            let input = real("1/3");
            Some(Box::new(move || {
                assert_eq!(
                    black_box(input.clone().sin().refine_sign_until(-128)),
                    Some(RealSign::Positive)
                );
            }))
        }
        "real.floor" => {
            let input = real("7/3");
            Some(Box::new(move || {
                drop(black_box(input.floor_certified().unwrap()));
            }))
        }
        "real.ceil" => {
            let input = real("7/3");
            Some(Box::new(move || {
                drop(black_box(input.ceil_certified().unwrap()));
            }))
        }
        _ => None,
    }
}

/// Retain complex rational components for binary arithmetic or squared norm.
/// The fixed divisor is nonzero and division failure aborts the run.
fn complex_runner(id: &str) -> Option<Runner> {
    let binary = match id {
        "complex.add" => Some(ComplexBinary::Add),
        "complex.subtract" => Some(ComplexBinary::Subtract),
        "complex.multiply" => Some(ComplexBinary::Multiply),
        "complex.divide" => Some(ComplexBinary::Divide),
        _ => None,
    };
    if let Some(operation) = binary {
        let left = Complex::new(real("7/13"), real("-11/17"));
        let right = Complex::new(real("19/23"), real("29/31"));
        return Some(Box::new(move || match operation {
            ComplexBinary::Add => drop(black_box(&left + &right)),
            ComplexBinary::Subtract => drop(black_box(&left - &right)),
            ComplexBinary::Multiply => drop(black_box(&left * &right)),
            ComplexBinary::Divide => drop(black_box((&left / &right).unwrap())),
        }));
    }
    if id == "complex.norm_squared" {
        let value = Complex::new(real("7/13"), real("-11/17"));
        return Some(Box::new(move || {
            drop(black_box(value.norm_squared()));
        }));
    }
    None
}

/// Select a fixed integer vector pair by dimension. The validated operation
/// selects arithmetic, dot product, norm, planar wedge or spatial cross product.
fn vector_runner(id: &str) -> Option<Runner> {
    let operation = id.split_once('.')?.1.to_owned();
    match id.split_once('.')?.0 {
        "vector2" => {
            let left = Vector2::new([r(3), r(-4)]);
            let right = Vector2::new([r(7), r(11)]);
            Some(Box::new(move || match operation.as_str() {
                "add" => drop(black_box(&left + &right)),
                "subtract" => drop(black_box(&left - &right)),
                "dot" => drop(black_box(left.dot(&right))),
                "norm" => drop(black_box(left.norm())),
                "wedge" => drop(black_box(left.wedge(&right))),
                _ => unreachable!(),
            }))
        }
        "vector3" => {
            let left = Vector3::new([r(3), r(-4), r(5)]);
            let right = Vector3::new([r(7), r(11), r(-13)]);
            Some(Box::new(move || match operation.as_str() {
                "add" => drop(black_box(&left + &right)),
                "subtract" => drop(black_box(&left - &right)),
                "dot" => drop(black_box(left.dot(&right))),
                "cross" => drop(black_box(left.cross(&right))),
                "norm" => drop(black_box(left.norm())),
                _ => unreachable!(),
            }))
        }
        "vector4" => {
            let left = Vector4::new([r(3), r(-4), r(5), r(-6)]);
            let right = Vector4::new([r(7), r(11), r(-13), r(17)]);
            Some(Box::new(move || match operation.as_str() {
                "add" => drop(black_box(&left + &right)),
                "subtract" => drop(black_box(&left - &right)),
                "dot" => drop(black_box(left.dot(&right))),
                "norm" => drop(black_box(left.norm())),
                _ => unreachable!(),
            }))
        }
        _ => None,
    }
}

/// Group nine exact integer entries into three consecutive rows.
fn matrix3(values: [i64; 9]) -> Matrix3 {
    Matrix3::new([
        [r(values[0]), r(values[1]), r(values[2])],
        [r(values[3]), r(values[4]), r(values[5])],
        [r(values[6]), r(values[7]), r(values[8])],
    ])
}

/// Group sixteen exact integer entries into four consecutive rows.
fn matrix4(values: [i64; 16]) -> Matrix4 {
    Matrix4::new([
        [r(values[0]), r(values[1]), r(values[2]), r(values[3])],
        [r(values[4]), r(values[5]), r(values[6]), r(values[7])],
        [r(values[8]), r(values[9]), r(values[10]), r(values[11])],
        [r(values[12]), r(values[13]), r(values[14]), r(values[15])],
    ])
}

/// Retain square matrices of order three or four for arithmetic, transpose,
/// determinant or inversion. The inverse probe clones the input on each call.
fn matrix_runner(id: &str) -> Option<Runner> {
    let (prefix, operation) = id.split_once('.')?;
    let operation = operation.to_owned();
    match prefix {
        "matrix3" => {
            let left = matrix3([2, -1, 3, 4, 0, 5, -2, 7, 1]);
            let right = matrix3([1, 2, 0, -3, 4, 1, 5, -2, 6]);
            Some(Box::new(move || match operation.as_str() {
                "add" => drop(black_box(&left + &right)),
                "subtract" => drop(black_box(&left - &right)),
                "multiply" => drop(black_box(&left * &right)),
                "transpose" => drop(black_box(left.transpose())),
                "determinant" => drop(black_box(left.determinant())),
                "inverse" => drop(black_box(left.clone().inverse())),
                _ => unreachable!(),
            }))
        }
        "matrix4" => {
            let left = matrix4([2, 1, 0, 3, -1, 4, 2, 0, 5, 0, 3, 1, 2, -2, 1, 6]);
            let right = matrix4([1, 0, 2, -1, 3, 1, 0, 4, -2, 5, 1, 0, 0, 2, 3, 1]);
            Some(Box::new(move || match operation.as_str() {
                "add" => drop(black_box(&left + &right)),
                "subtract" => drop(black_box(&left - &right)),
                "multiply" => drop(black_box(&left * &right)),
                "transpose" => drop(black_box(left.transpose())),
                "determinant" => drop(black_box(left.determinant())),
                "inverse" => drop(black_box(left.clone().inverse())),
                _ => unreachable!(),
            }))
        }
        _ => None,
    }
}

/// Reuse the latency closure so each discrete query checks the same
/// expected result and requires the same certified predicates.
fn relation_runner(id: &str) -> Option<Runner> {
    let run = crate::RelationBenchmark::find(id)?.hyper_runner(POLICY);
    Some(Box::new(move || {
        black_box(run());
    }))
}

/// Retain integer points and circle parameters for planar predicates and metrics.
/// Segment distance uses projection bounds to select the closest feature.
fn geometry2_runner(id: &str) -> Option<Runner> {
    match id {
        "geometry2.orientation" => {
            let a = p2(0, 0);
            let b = p2(13, 2);
            let query = p2(3, 17);
            return Some(Box::new(move || {
                black_box(orient2(&a, &b, &query, POLICY));
            }));
        }
        "geometry2.area" => {
            let a = p2(0, 0);
            let b = p2(13, 2);
            let query = p2(3, 17);
            return Some(Box::new(move || {
                drop(black_box(orient2d_value(&a, &b, &query)));
            }));
        }
        _ => {}
    }

    match id {
        "geometry2.incircle" => {
            let a = p2(0, 0);
            let b = p2(13, 2);
            let c = p2(3, 17);
            let query = p2(4, 4);
            Some(Box::new(move || {
                black_box(incircle2(&a, &b, &c, &query, POLICY));
            }))
        }
        "geometry2.line_intersection.checked" => Some(measured(planar_benchmark::intersection())),
        "geometry2.circle_line.checked" => Some(measured(planar_benchmark::circle_line(POLICY))),
        "geometry2.circle_segment.checked" => {
            Some(measured(planar_benchmark::circle_segment(POLICY)))
        }
        "geometry2.circle_point_distance.checked" => {
            Some(measured(planar_benchmark::circle_point_distance()))
        }
        "geometry2.circle_circle_distance.checked" => {
            Some(measured(planar_benchmark::circle_gap(POLICY)))
        }
        "geometry2.point_distance.checked" => Some(measured(planar_benchmark::point_distance())),
        "geometry2.line_point_distance" => {
            let a = p2(0, 0);
            let b = p2(13, 2);
            let query = p2(3, 17);
            Some(Box::new(move || {
                let direction = &b - &a;
                drop(black_box(
                    (direction.wedge(&(&query - &a)).abs() / direction.norm()).unwrap(),
                ));
            }))
        }
        "geometry2.segment_point_distance" => {
            let a = p2(0, 0);
            let b = p2(13, 2);
            let query = p2(3, 17);
            Some(Box::new(move || {
                let direction = &b - &a;
                let offset = &query - &a;
                let projection = direction.dot(&offset);
                let output = if projection
                    .partial_cmp(&Real::zero())
                    .expect("integer projection sign")
                    != Ordering::Greater
                {
                    offset.norm()
                } else if projection
                    .partial_cmp(&direction.norm_squared())
                    .expect("integer projection extent")
                    != Ordering::Less
                {
                    (&query - &b).norm()
                } else {
                    (direction.wedge(&offset).abs() / direction.norm()).unwrap()
                };
                drop(black_box(output));
            }))
        }
        _ => None,
    }
}

/// Retain spatial inputs for orientation, the signed determinant, incidence and
/// distances. Named triangle cases check a certified Boolean on each invocation.
fn geometry3_runner(id: &str) -> Option<Runner> {
    match id {
        "geometry3.orientation" => {
            let a = p3(0, 0, 0);
            let b = p3(13, 2, 1);
            let c = p3(3, 17, -2);
            let d = p3(4, 5, 19);
            return Some(Box::new(move || {
                black_box(orient3(&a, &b, &c, &d, POLICY));
            }));
        }
        "geometry3.volume" => {
            let a = p3(0, 0, 0);
            let b = p3(13, 2, 1);
            let c = p3(3, 17, -2);
            let d = p3(4, 5, 19);
            return Some(Box::new(move || {
                let rows = [
                    [&a.x - &d.x, &a.y - &d.y, &a.z - &d.z],
                    [&b.x - &d.x, &b.y - &d.y, &b.z - &d.z],
                    [&c.x - &d.x, &c.y - &d.y, &c.z - &d.z],
                ];
                drop(black_box(Matrix3::new(rows).determinant()));
            }));
        }
        _ => {}
    }

    if let Some(query) = crate::TriangleBenchmark::from_id(id) {
        let run = query.hyper_runner(POLICY);
        return Some(Box::new(move || {
            black_box(run());
        }));
    }

    match id {
        "geometry3.point_distance" => {
            let a = p3(0, 0, 0);
            let b = p3(3, 4, 12);
            Some(Box::new(move || drop(black_box((&a - &b).norm()))))
        }
        "geometry3.line_point_distance" => {
            let a = p3(0, 0, 0);
            let b = p3(13, 2, 1);
            let query = p3(3, 17, -2);
            Some(Box::new(move || {
                let direction = &b - &a;
                drop(black_box(
                    (direction.cross(&(&query - &a)).norm() / direction.norm()).unwrap(),
                ));
            }))
        }
        "geometry3.segment_point_distance" => {
            let a = p3(0, 0, 0);
            let b = p3(13, 2, 1);
            let query = p3(3, 17, -2);
            Some(Box::new(move || {
                let direction = &b - &a;
                let offset = &query - &a;
                let projection = direction.dot(&offset);
                let output = if projection
                    .partial_cmp(&Real::zero())
                    .expect("integer projection sign")
                    != Ordering::Greater
                {
                    offset.norm()
                } else if projection
                    .partial_cmp(&direction.norm_squared())
                    .expect("integer projection extent")
                    != Ordering::Less
                {
                    (&query - &b).norm()
                } else {
                    (direction.cross(&offset).norm() / direction.norm()).unwrap()
                };
                drop(black_box(output));
            }))
        }
        "geometry3.plane_point_distance" => {
            let plane = Plane3 {
                normal: p3(0, 0, 1),
                offset: r(0),
            };
            let query = p3(3, 4, 12);
            Some(Box::new(move || {
                drop(black_box(
                    (point_plane_value(&plane, &query).abs() / plane.normal.to_vector().norm())
                        .unwrap(),
                ));
            }))
        }
        _ => None,
    }
}

/// Observe each checked output and release it in the measured iteration.
fn measured<T>(run: impl Fn() -> T + 'static) -> Runner {
    Box::new(move || drop(black_box(run())))
}

/// Retain a monic cubic and quadratic factor for evaluation and algebra.
/// Reuse the latency fixtures for the discriminant, counts and isolation.
fn polynomial_runner(id: &str) -> Option<Runner> {
    let left = cubic_benchmark::COEFFICIENTS.map(r);
    let right = [2, -3, 1].map(r);

    if id == "polynomial.evaluate" {
        return Some(Box::new(move || {
            drop(black_box(Real::eval_poly(&left, &r(7))));
        }));
    }

    if let Some(operation) = indexed_suffix(id, "polynomial.binary_", 4) {
        return Some(Box::new(move || {
            let output = match operation {
                0 => Real::eval_poly(&left, &r(7)) + Real::eval_poly(&right, &r(7)),
                1 => Real::eval_poly(&left, &r(7)) - Real::eval_poly(&right, &r(7)),
                2 => Real::eval_poly(&left, &r(7)) * Real::eval_poly(&right, &r(7)),
                3 => Real::eval_poly(
                    &subresultant_chain_univariate_polynomials(&left, &right, -128)
                        .unwrap()
                        .steps[0]
                        .remainder,
                    &r(7),
                ),
                4 => Real::eval_poly(&left, &Real::eval_poly(&right, &r(7))),
                _ => unreachable!(),
            };
            drop(black_box(output));
        }));
    }

    match id {
        "polynomial.derivative" => {
            let derivative = [r(-12), r(6)];
            Some(Box::new(move || {
                drop(black_box(Real::eval_poly(&derivative, &r(7))));
            }))
        }
        "polynomial.resultant" => Some(Box::new(move || {
            drop(black_box(
                resultant_univariate_polynomials(&left, &right, -128).unwrap(),
            ));
        })),
        "polynomial.cubic_discriminant" => Some(measured(cubic_benchmark::discriminant())),
        "polynomial.gcd" => Some(Box::new(move || {
            drop(black_box(
                subresultant_chain_univariate_polynomials(&left, &right, -128).unwrap(),
            ));
        })),
        "polynomial.square_free" => Some(Box::new(move || {
            drop(black_box(square_free_part(left.to_vec(), POLICY)));
        })),
        "polynomial.sturm_total" => Some(measured(cubic_benchmark::total(POLICY))),
        "polynomial.sturm_closed_1_2" => Some(measured(cubic_benchmark::closed_interval(POLICY))),
        "polynomial.isolate_cubic" => Some(measured(cubic_benchmark::isolation(POLICY))),
        _ => None,
    }
}

/// Evaluate rows at 7 then the resulting polynomial at 3, or compute a system
/// resultant retaining the first parameter. The resultant outcome is dropped.
fn bivariate_runner(id: &str) -> Option<Runner> {
    let left = BivariatePolynomial::new(vec![vec![r(0), r(1)], vec![r(-1), r(0)]]);
    if id == "bivariate.evaluate" {
        return Some(Box::new(move || {
            let coefficients = left
                .coefficients
                .iter()
                .map(|row| Real::eval_poly(row, &r(7)))
                .collect::<Vec<_>>();
            drop(black_box(Real::eval_poly(&coefficients, &r(3))));
        }));
    }
    if id == "bivariate.resultant" {
        let right = BivariatePolynomial::new(vec![vec![r(-1), r(1)], vec![r(1), r(0)]]);
        return Some(Box::new(move || {
            drop(black_box(resultant_bivariate_polynomial_system(
                &left,
                &right,
                CurveResultantParameter::First,
                CurveIntersectionResultantConfig::default(),
            )));
        }));
    }
    None
}

/// Retain six planar points and construct a fresh Delaunay complex per call.
/// A failed construction panics.
fn triangulation_runner(id: &str) -> Option<Runner> {
    if id != "triangulation.delaunay_complex" {
        return None;
    }
    let points = [[0, 0], [6, 0], [7, 4], [3, 7], [-2, 4], [2, 3]]
        .into_iter()
        .map(|point| PointD::new(vec![r(point[0]), r(point[1])]))
        .collect::<Vec<_>>();
    Some(Box::new(move || {
        drop(black_box(
            hypertri::nd::delaunay_complex(&TRI_CONTEXT, &points).unwrap(),
        ));
    }))
}

/// Use the checked curve timing closures with identical retained operands.
fn curve_runner(id: &str) -> Option<Runner> {
    match id {
        "curve.line_length.checked" => Some(measured(curve_benchmark::line_length())),
        "curve.line_side.checked" => Some(measured(curve_benchmark::line_side())),
        "curve.line_contains_point.checked" => {
            Some(measured(curve_benchmark::line_contains_point()))
        }
        "curve.line_intersection_topology.checked" => {
            Some(measured(curve_benchmark::intersection()))
        }
        "curve.line_intersection_witness.checked" => {
            Some(measured(curve_benchmark::intersection()))
        }
        "curve.segment_dispatch.checked" => Some(measured(curve_benchmark::segment_dispatch())),
        "curve.supporting_line_circle.checked" => {
            Some(measured(curve_benchmark::supporting_line_circle()))
        }
        "curve.circle_point_distance.checked" => {
            Some(measured(curve_benchmark::circle_point_distance()))
        }
        "curve.circle_circle_relation.checked" => {
            Some(measured(curve_benchmark::circle_circle_relation()))
        }

        _ => None,
    }
}

/// Use the checked mesh timing closures with identical retained operands.
fn mesh_runner(id: &str) -> Option<Runner> {
    match id {
        "mesh.plane_point_classification.checked" => Some(measured(
            mesh_benchmark::plane_point_classification(MESH_CONTEXT),
        )),
        "mesh.triangle_contains_point.checked" => Some(measured(
            mesh_benchmark::triangle_contains_point(MESH_CONTEXT),
        )),
        "mesh.triangle_contains_point_strictly.checked" => Some(measured(
            mesh_benchmark::triangle_contains_point_strictly(MESH_CONTEXT),
        )),
        "mesh.triangle_boundary_point.checked" => Some(measured(
            mesh_benchmark::triangle_boundary_point(MESH_CONTEXT),
        )),
        "mesh.triangle_triangle_intersection.checked" => Some(measured(
            mesh_benchmark::triangle_triangle_intersection(MESH_CONTEXT),
        )),

        _ => None,
    }
}

/// Use the checked path timing closures with identical retained operands.
fn path_runner(id: &str) -> Option<Runner> {
    match id {
        "path.line_length.checked" => Some(measured(path_benchmark::line_length(POLICY))),
        "path.line_axis_classification.checked" => {
            Some(measured(path_benchmark::line_axis_classification(POLICY)))
        }
        "path.line_endpoint_equality.checked" => {
            Some(measured(path_benchmark::line_endpoint_equality(POLICY)))
        }
        "path.line_parameter_order.checked" => {
            Some(measured(path_benchmark::line_parameter_order(POLICY)))
        }
        "path.circle_point_membership.checked" => {
            Some(measured(path_benchmark::circle_point_membership(POLICY)))
        }
        "path.circle_segment_intersection.checked" => Some(measured(
            path_benchmark::circle_segment_intersection(POLICY),
        )),
        "path.circle_circle_relation.checked" => {
            Some(measured(path_benchmark::circle_circle_relation(POLICY)))
        }

        _ => None,
    }
}

#[cfg(test)]
/// Check successful catalog dispatch and rejection of invalid operation spellings.
mod tests {
    use std::collections::BTreeSet;

    use super::*;

    /// Reject unknown operations before a worker can enter a partial dispatch
    /// table or a noncanonical integer suffix can alias an existing fixture.
    #[test]
    fn malformed_operations_fail_at_construction() {
        for id in [
            "vector2.cross",
            "vector3.",
            "matrix4.trace",
            "geometry2.line_relation_00",
            "polynomial.binary_+1",
        ] {
            assert!(HyperMemoryOperation::new(id).is_err(), "{id}");
        }
    }

    /// Execute each distinct catalog entry once with its retained inputs.
    #[test]
    fn catalog_has_160_unique_executable_hyper_operations() {
        assert_eq!(COMPARABLE_OPERATION_IDS.len(), 160);
        assert_eq!(
            COMPARABLE_OPERATION_IDS
                .iter()
                .copied()
                .collect::<BTreeSet<_>>()
                .len(),
            COMPARABLE_OPERATION_IDS.len()
        );
        for id in COMPARABLE_OPERATION_IDS {
            let mut operation = HyperMemoryOperation::new(id)
                .unwrap_or_else(|error| panic!("could not construct {id}: {error}"));
            operation.run_iterations(1);
        }
    }
}
