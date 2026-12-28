//! Criterion latency comparisons for the default operation families.
//! The benchmark group runs the registration functions below. Some
//! pairs capture different amounts of work, including result conversion.
//! Named relation and triangle fixtures check their expected answers on each call.

use std::cmp::Ordering;
use std::hint::black_box;

use criterion::Criterion;
use exactcore_hyper_comparison::linear::{
    MatrixBinary, VectorBinary, bareiss_determinant_projection, bareiss_inverse_projection,
    matrix_binary_projection, matrix_transpose_projection, vector_binary_projection,
    vector_cross3_projection, vector_dot_projection, vector_norm_projection,
};
use exactcore_hyper_comparison::lines::{
    Line2IntersectionProjection, line2_intersection_projection,
};
use exactcore_hyper_comparison::metrics::{
    circle2_point_excess_projection, circle2_segment_excess_sign, disk2_gap_projection,
    disk2_line_gap_sign, line2_point_distance_projection, line3_point_distance_projection,
    plane3_point_distance_projection, point2_distance_projection, point3_distance_projection,
    segment2_point_distance_projection, segment3_point_distance_projection,
};
use exactcore_hyper_comparison::{
    ComplexBinary, ExprBinary, ExprUnary, RELATION_BENCHMARKS, RationalBinary, RationalUnary,
    RealRootCount, TriangleBenchmark, area2, bivariate_eval, bivariate_resultant_eval,
    complex_binary, complex_norm_squared, cubic_benchmark, expr_binary, expr_constant,
    expr_floor_ceil, expr_sign_unary, expr_unary, incircle2, orientation2, orientation3,
    polynomial_binary_eval, polynomial_derivative_eval, polynomial_discriminant, polynomial_eval,
    polynomial_gcd_degree, polynomial_resultant, polynomial_root_count,
    polynomial_root_count_interval, polynomial_root_interval_projections,
    polynomial_square_free_degree, rational_binary, rational_compare, rational_parts,
    rational_unary, triangle3_relation, volume3,
};
use hyperlattice::{Complex, Matrix3, Matrix4, Point3, Vector2, Vector3, Vector4};
use hyperlimit::{
    Plane3, PredicatePolicy, incircle2 as hyper_incircle2, orient2, orient2d_value, orient3,
    point_plane_value,
};
use hyperreal::{Rational, Real, RealSign};

/// Allow the −512 terminal where supported. Individual outcomes can carry weaker
/// certainty than an exact result, so running a fixture alone proves no accuracy claim.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Shared timing and retained-fixture setup.
mod support;
use exactcore_hyper_comparison::{planar_benchmark, polynomial_benchmark as poly};
use support::{checked, pair};

/// Implementation suffix used by Criterion and both analysis tiers.
const HYPER_LABEL: &str = "hyper";

/// Parse a fixed fraction exactly and panic if the fixture text is invalid.
fn rational(text: &str) -> Rational {
    text.parse().unwrap()
}

/// Embed a parsed rational literal in a real expression without binary64 conversion.
fn real(text: &str) -> Real {
    Real::new(rational(text))
}

/// Lift one signed integer coefficient or coordinate exactly.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Construct a Cartesian planar predicate input from integer coordinates.
fn p2(x: i64, y: i64) -> hyperlimit::Point2 {
    hyperlimit::Point2::new(r(x), r(y))
}

/// Construct a Cartesian spatial predicate input from integer coordinates.
fn p3(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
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

/// Time exact fraction arithmetic, symbolic real operations on small fractions,
/// constants, sign refinement of sin(1/3) to −128 and certified integer rounding.
/// Some oracle calls include text or floating-point conversion.
fn scalar_benchmarks(criterion: &mut Criterion) {
    let left_text = "123456789/1000003";
    let right_text = "-987654321/1000033";
    let left = rational(left_text);
    let right = rational(right_text);
    for (id, operation) in [
        ("rational.add", RationalBinary::Add),
        ("rational.subtract", RationalBinary::Subtract),
        ("rational.multiply", RationalBinary::Multiply),
        ("rational.divide", RationalBinary::Divide),
    ] {
        pair(
            criterion,
            id,
            || rational_binary(operation, black_box(left_text), black_box(right_text)).unwrap(),
            || match operation {
                RationalBinary::Add => black_box(&left + &right),
                RationalBinary::Subtract => black_box(&left - &right),
                RationalBinary::Multiply => black_box(&left * &right),
                RationalBinary::Divide => black_box(&left / &right),
            },
        );
    }
    for (id, operation) in [
        ("rational.negate", RationalUnary::Negate),
        ("rational.absolute", RationalUnary::Absolute),
        ("rational.reciprocal", RationalUnary::Reciprocal),
    ] {
        pair(
            criterion,
            id,
            || rational_unary(operation, black_box(left_text)).unwrap(),
            || match operation {
                RationalUnary::Negate => -&left,
                RationalUnary::Absolute => {
                    if left.is_negative() {
                        -&left
                    } else {
                        left.clone()
                    }
                }
                RationalUnary::Reciprocal => left.clone().inverse().unwrap(),
            },
        );
    }
    pair(
        criterion,
        "rational.compare",
        || rational_compare(black_box(left_text), black_box(right_text)).unwrap(),
        || left.partial_cmp(black_box(&right)),
    );
    pair(
        criterion,
        "rational.parts",
        || rational_parts(black_box(left_text)).unwrap(),
        || (left.numerator().clone(), left.denominator().clone()),
    );

    let unary_input = "1/3";
    let input = real(unary_input);
    for (id, operation, root_degree) in [
        ("real.negate", ExprUnary::Negate, 0),
        ("real.absolute", ExprUnary::Absolute, 0),
        ("real.sqrt", ExprUnary::Sqrt, 0),
        ("real.cbrt", ExprUnary::Cbrt, 0),
        ("real.root_n", ExprUnary::RootN, 5),
        ("real.exp", ExprUnary::Exp, 0),
        ("real.ln", ExprUnary::Ln, 0),
        ("real.log2", ExprUnary::Log2, 0),
        ("real.log10", ExprUnary::Log10, 0),
        ("real.sin", ExprUnary::Sin, 0),
        ("real.cos", ExprUnary::Cos, 0),
        ("real.tan", ExprUnary::Tan, 0),
        ("real.asin", ExprUnary::Asin, 0),
        ("real.acos", ExprUnary::Acos, 0),
        ("real.atan", ExprUnary::Atan, 0),
        ("real.square", ExprUnary::Square, 0),
        ("real.exp2", ExprUnary::Exp2, 0),
        ("real.exp10", ExprUnary::Exp10, 0),
        ("real.cot", ExprUnary::Cot, 0),
    ] {
        pair(
            criterion,
            id,
            || expr_unary(operation, black_box(unary_input), root_degree),
            || match operation {
                ExprUnary::Negate => -input.clone(),
                ExprUnary::Absolute => input.clone().abs(),
                ExprUnary::Sqrt => input.clone().sqrt().unwrap(),
                ExprUnary::Cbrt => input.clone().cbrt().unwrap(),
                ExprUnary::RootN => input.clone().root_n(root_degree).unwrap(),
                ExprUnary::Exp => input.clone().exp().unwrap(),
                ExprUnary::Ln => input.clone().ln().unwrap(),
                ExprUnary::Log2 => input.clone().log2().unwrap(),
                ExprUnary::Log10 => input.clone().log10().unwrap(),
                ExprUnary::Sin => input.clone().sin(),
                ExprUnary::Cos => input.clone().cos(),
                ExprUnary::Tan => input.clone().tan().unwrap(),
                ExprUnary::Asin => input.clone().asin().unwrap(),
                ExprUnary::Acos => input.clone().acos().unwrap(),
                ExprUnary::Atan => input.clone().atan().unwrap(),
                ExprUnary::Square => input.clone().powi_i64(2).unwrap(),
                ExprUnary::Exp2 => r(2).pow(input.clone()).unwrap(),
                ExprUnary::Exp10 => r(10).pow(input.clone()).unwrap(),
                ExprUnary::Cot => (input.clone().cos() / input.clone().sin()).unwrap(),
            },
        );
    }

    let binary_left = real("7/3");
    let binary_right = real("5/11");
    for (id, operation, parameter) in [
        ("real.add", ExprBinary::Add, 0),
        ("real.subtract", ExprBinary::Subtract, 0),
        ("real.multiply", ExprBinary::Multiply, 0),
        ("real.divide", ExprBinary::Divide, 0),
        ("real.powi", ExprBinary::IntegerPower, 7),
    ] {
        pair(
            criterion,
            id,
            || expr_binary(operation, "7/3", "5/11", parameter),
            || match operation {
                ExprBinary::Add => binary_left.clone() + binary_right.clone(),
                ExprBinary::Subtract => binary_left.clone() - binary_right.clone(),
                ExprBinary::Multiply => binary_left.clone() * binary_right.clone(),
                ExprBinary::Divide => (binary_left.clone() / binary_right.clone()).unwrap(),
                ExprBinary::IntegerPower => binary_left.clone().powi_i64(parameter).unwrap(),
            },
        );
    }
    pair(criterion, "real.pi", || expr_constant(0), Real::pi);
    pair(criterion, "real.e", || expr_constant(1), Real::e);
    pair(
        criterion,
        "real.sin_sign",
        || {
            let sign = expr_sign_unary(ExprUnary::Sin, unary_input, 0);
            assert_eq!(sign, 1);
            sign
        },
        || {
            let sign = input.clone().sin().refine_sign_until(-128);
            assert_eq!(sign, Some(RealSign::Positive));
            sign
        },
    );
    pair(
        criterion,
        "real.floor",
        || expr_floor_ceil(false, "7/3").unwrap(),
        || binary_left.floor_certified().unwrap(),
    );
    pair(
        criterion,
        "real.ceil",
        || expr_floor_ceil(true, "7/3").unwrap(),
        || binary_left.ceil_certified().unwrap(),
    );
}

/// Exercise rational complex arithmetic, integer vectors of dimensions two
/// through four and square matrices of orders three and four. Inverse cases
/// compare CORE's raw Bareiss scalar and block with the Rust inverse workload.
fn linear_algebra_benchmarks(criterion: &mut Criterion) {
    let complex_left = Complex::new(real("7/13"), real("-11/17"));
    let complex_right = Complex::new(real("19/23"), real("29/31"));
    for (id, operation) in [
        ("complex.add", ComplexBinary::Add),
        ("complex.subtract", ComplexBinary::Subtract),
        ("complex.multiply", ComplexBinary::Multiply),
        ("complex.divide", ComplexBinary::Divide),
    ] {
        pair(
            criterion,
            id,
            || complex_binary(operation, ("7/13", "-11/17"), ("19/23", "29/31")).unwrap(),
            || match operation {
                ComplexBinary::Add => &complex_left + &complex_right,
                ComplexBinary::Subtract => &complex_left - &complex_right,
                ComplexBinary::Multiply => &complex_left * &complex_right,
                ComplexBinary::Divide => (&complex_left / &complex_right).unwrap(),
            },
        );
    }
    pair(
        criterion,
        "complex.norm_squared",
        || complex_norm_squared("7/13", "-11/17").unwrap(),
        || complex_left.norm_squared(),
    );

    let left2 = [3, -4];
    let right2 = [7, 11];
    let a2 = Vector2::new(left2.map(r));
    let b2 = Vector2::new(right2.map(r));
    pair(
        criterion,
        "vector2.add",
        || vector_binary_projection(VectorBinary::Add, &left2, &right2).unwrap(),
        || &a2 + &b2,
    );
    pair(
        criterion,
        "vector2.subtract",
        || vector_binary_projection(VectorBinary::Subtract, &left2, &right2).unwrap(),
        || &a2 - &b2,
    );
    pair(
        criterion,
        "vector2.dot",
        || vector_dot_projection(&left2, &right2).unwrap(),
        || a2.dot(&b2),
    );
    pair(
        criterion,
        "vector2.norm",
        || vector_norm_projection(&left2).unwrap(),
        || a2.norm(),
    );
    pair(
        criterion,
        "vector2.wedge",
        || area2([0, 0, left2[0], left2[1], right2[0], right2[1]]),
        || a2.wedge(&b2),
    );

    let left3 = [3, -4, 5];
    let right3 = [7, 11, -13];
    let a3 = Vector3::new(left3.map(r));
    let b3 = Vector3::new(right3.map(r));
    pair(
        criterion,
        "vector3.add",
        || vector_binary_projection(VectorBinary::Add, &left3, &right3).unwrap(),
        || &a3 + &b3,
    );
    pair(
        criterion,
        "vector3.subtract",
        || vector_binary_projection(VectorBinary::Subtract, &left3, &right3).unwrap(),
        || &a3 - &b3,
    );
    pair(
        criterion,
        "vector3.dot",
        || vector_dot_projection(&left3, &right3).unwrap(),
        || a3.dot(&b3),
    );
    pair(
        criterion,
        "vector3.cross",
        || vector_cross3_projection(left3, right3).unwrap(),
        || a3.cross(&b3),
    );
    pair(
        criterion,
        "vector3.norm",
        || vector_norm_projection(&left3).unwrap(),
        || a3.norm(),
    );

    let left4 = [3, -4, 5, -6];
    let right4 = [7, 11, -13, 17];
    let a4 = Vector4::new(left4.map(r));
    let b4 = Vector4::new(right4.map(r));
    pair(
        criterion,
        "vector4.add",
        || vector_binary_projection(VectorBinary::Add, &left4, &right4).unwrap(),
        || &a4 + &b4,
    );
    pair(
        criterion,
        "vector4.subtract",
        || vector_binary_projection(VectorBinary::Subtract, &left4, &right4).unwrap(),
        || &a4 - &b4,
    );
    pair(
        criterion,
        "vector4.dot",
        || vector_dot_projection(&left4, &right4).unwrap(),
        || a4.dot(&b4),
    );
    pair(
        criterion,
        "vector4.norm",
        || vector_norm_projection(&left4).unwrap(),
        || a4.norm(),
    );

    let left3m = [2, -1, 3, 4, 0, 5, -2, 7, 1];
    let right3m = [1, 2, 0, -3, 4, 1, 5, -2, 6];
    let a3m = matrix3(left3m);
    let b3m = matrix3(right3m);
    for (id, operation) in [
        ("matrix3.add", MatrixBinary::Add),
        ("matrix3.subtract", MatrixBinary::Subtract),
        ("matrix3.multiply", MatrixBinary::Multiply),
    ] {
        pair(
            criterion,
            id,
            || matrix_binary_projection(operation, &left3m, &right3m).unwrap(),
            || match operation {
                MatrixBinary::Add => &a3m + &b3m,
                MatrixBinary::Subtract => &a3m - &b3m,
                MatrixBinary::Multiply => &a3m * &b3m,
            },
        );
    }
    pair(
        criterion,
        "matrix3.transpose",
        || matrix_transpose_projection(&left3m).unwrap(),
        || a3m.transpose(),
    );
    pair(
        criterion,
        "matrix3.determinant",
        || bareiss_determinant_projection(&left3m).unwrap(),
        || a3m.determinant(),
    );
    pair(
        criterion,
        "matrix3.inverse",
        || bareiss_inverse_projection(&left3m).unwrap(),
        || a3m.clone().inverse(),
    );

    let left4m = [2, 1, 0, 3, -1, 4, 2, 0, 5, 0, 3, 1, 2, -2, 1, 6];
    let right4m = [1, 0, 2, -1, 3, 1, 0, 4, -2, 5, 1, 0, 0, 2, 3, 1];
    let a4m = matrix4(left4m);
    let b4m = matrix4(right4m);
    for (id, operation) in [
        ("matrix4.add", MatrixBinary::Add),
        ("matrix4.subtract", MatrixBinary::Subtract),
        ("matrix4.multiply", MatrixBinary::Multiply),
    ] {
        pair(
            criterion,
            id,
            || matrix_binary_projection(operation, &left4m, &right4m).unwrap(),
            || match operation {
                MatrixBinary::Add => &a4m + &b4m,
                MatrixBinary::Subtract => &a4m - &b4m,
                MatrixBinary::Multiply => &a4m * &b4m,
            },
        );
    }
    pair(
        criterion,
        "matrix4.transpose",
        || matrix_transpose_projection(&left4m).unwrap(),
        || a4m.transpose(),
    );
    pair(
        criterion,
        "matrix4.determinant",
        || bareiss_determinant_projection(&left4m).unwrap(),
        || a4m.determinant(),
    );
    pair(
        criterion,
        "matrix4.inverse",
        || bareiss_inverse_projection(&left4m).unwrap(),
        || a4m.clone().inverse(),
    );
}

/// Register each discrete relation with the same integer inputs, operation
/// selector and checked result in all three implementations.
fn relation_benchmarks(criterion: &mut Criterion) {
    for &query in RELATION_BENCHMARKS {
        pair(
            criterion,
            query.id(),
            || query.oracle(),
            query.hyper_runner(POLICY),
        );
    }
}

/// Measure orientation, line construction, circle relations and planar distances.
fn geometry_2d_benchmarks(criterion: &mut Criterion) {
    let triangle = [0, 0, 13, 2, 3, 17];
    let a = p2(0, 0);
    let b = p2(13, 2);
    let query = p2(3, 17);
    pair(
        criterion,
        "geometry2.orientation",
        || orientation2(triangle),
        || orient2(&a, &b, &query, POLICY),
    );
    pair(
        criterion,
        "geometry2.area",
        || area2(triangle),
        || orient2d_value(&a, &b, &query),
    );
    let lines = [0, 0, 13, 2, 3, 17, 19, -7];
    pair(
        criterion,
        "geometry2.line_intersection.checked",
        checked(
            || line2_intersection_projection(lines).unwrap(),
            Line2IntersectionProjection::Point([13.0, 2.0]),
        ),
        planar_benchmark::intersection(),
    );
    pair(
        criterion,
        "geometry2.incircle",
        || incircle2([0, 0, 13, 2, 3, 17, 4, 4]),
        || hyper_incircle2(&a, &b, &query, &p2(4, 4), POLICY),
    );
    pair(
        criterion,
        "geometry2.circle_line.checked",
        checked(|| disk2_line_gap_sign(5, [0, 0, -10, 7, 10, 7]).unwrap(), 1),
        planar_benchmark::circle_line(POLICY),
    );
    pair(
        criterion,
        "geometry2.circle_segment.checked",
        checked(
            || circle2_segment_excess_sign(5, [0, 0, -10, 7, 10, 7]).unwrap(),
            1,
        ),
        planar_benchmark::circle_segment(POLICY),
    );
    pair(
        criterion,
        "geometry2.circle_point_distance.checked",
        planar_benchmark::projected_metric(
            || circle2_point_excess_projection(5, [0, 0, 13, 7]).unwrap(),
            218_f64.sqrt() - 5.0,
        ),
        planar_benchmark::circle_point_distance(),
    );
    pair(
        criterion,
        "geometry2.circle_circle_distance.checked",
        planar_benchmark::projected_metric(
            || disk2_gap_projection(5, 7, [0, 0, 17, 4]).unwrap(),
            305_f64.sqrt() - 12.0,
        ),
        planar_benchmark::circle_gap(POLICY),
    );
    pair(
        criterion,
        "geometry2.point_distance.checked",
        checked(|| point2_distance_projection([0, 0, 3, 4]).unwrap(), 5.0),
        planar_benchmark::point_distance(),
    );
    pair(
        criterion,
        "geometry2.line_point_distance",
        || line2_point_distance_projection([0, 0, 13, 2, 3, 17]).unwrap(),
        || {
            let direction = &b - &a;
            (direction.wedge(&(&query - &a)).abs() / direction.norm()).unwrap()
        },
    );
    pair(
        criterion,
        "geometry2.segment_point_distance",
        || segment2_point_distance_projection([0, 0, 13, 2, 3, 17]).unwrap(),
        || {
            let direction = &b - &a;
            let offset = &query - &a;
            let projection = direction.dot(&offset);
            if projection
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
            }
        },
    );
}

/// Measure orientation, signed tetrahedral determinant, spatial distances
/// and checked triangle contacts.
fn geometry_3d_benchmarks(criterion: &mut Criterion) {
    let tetrahedron = [0, 0, 0, 13, 2, 1, 3, 17, -2, 4, 5, 19];
    let a = p3(0, 0, 0);
    let b = p3(13, 2, 1);
    let c = p3(3, 17, -2);
    let d = p3(4, 5, 19);
    pair(
        criterion,
        "geometry3.orientation",
        || orientation3(tetrahedron),
        || orient3(&a, &b, &c, &d, POLICY),
    );
    pair(
        criterion,
        "geometry3.volume",
        || volume3(tetrahedron),
        || {
            let rows = [
                [&a.x - &d.x, &a.y - &d.y, &a.z - &d.z],
                [&b.x - &d.x, &b.y - &d.y, &b.z - &d.z],
                [&c.x - &d.x, &c.y - &d.y, &c.z - &d.z],
            ];
            Matrix3::new(rows).determinant()
        },
    );

    let plane = Plane3 {
        normal: p3(0, 0, 1),
        offset: r(0),
    };
    pair(
        criterion,
        "geometry3.point_distance",
        || point3_distance_projection([0, 0, 0, 3, 4, 12]).unwrap(),
        || (&p3(0, 0, 0) - &p3(3, 4, 12)).norm(),
    );
    pair(
        criterion,
        "geometry3.line_point_distance",
        || line3_point_distance_projection([0, 0, 0, 13, 2, 1, 3, 17, -2]).unwrap(),
        || {
            let direction = &b - &a;
            (direction.cross(&(&c - &a)).norm() / direction.norm()).unwrap()
        },
    );
    pair(
        criterion,
        "geometry3.segment_point_distance",
        || segment3_point_distance_projection([0, 0, 0, 13, 2, 1, 3, 17, -2]).unwrap(),
        || {
            let direction = &b - &a;
            let offset = &c - &a;
            let projection = direction.dot(&offset);
            if projection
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
                (&c - &b).norm()
            } else {
                (direction.cross(&offset).norm() / direction.norm()).unwrap()
            }
        },
    );
    pair(
        criterion,
        "geometry3.plane_point_distance",
        || plane3_point_distance_projection([0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, 12]).unwrap(),
        || {
            (point_plane_value(&plane, &p3(3, 4, 12)).abs() / plane.normal.to_vector().norm())
                .unwrap()
        },
    );

    for id in [
        "geometry3.triangle_is_coplanar",
        "geometry3.triangle_contains",
        "geometry3.triangle_on_edge",
        "geometry3.triangle_inside",
        "geometry3.triangle_intersects_segment",
        "geometry3.triangle_intersects_line",
        "geometry3.triangle_intersects_triangle",
    ] {
        let query = TriangleBenchmark::from_id(id).expect("registered triangle workload");
        let coordinates = query.coordinates();
        pair(
            criterion,
            id,
            || {
                let status = triangle3_relation(query as i32, &coordinates);
                assert_eq!(status, i32::from(query.expected()), "{id}");
                status
            },
            query.hyper_runner(POLICY),
        );
    }
}

/// Check each polynomial projection after performing the underlying operation.
/// The monic remainder uses a nonfactor and square-free reduction removes a
/// repeated root. Sturm counts and isolation have distinct contracts.
fn polynomial_benchmarks(criterion: &mut Criterion) {
    let left = cubic_benchmark::COEFFICIENTS;
    let right = poly::FACTOR;
    pair(
        criterion,
        "polynomial.horner_at_7",
        checked(|| polynomial_eval(&left, 7).unwrap(), "120".to_owned()),
        poly::evaluate(),
    );
    pair(
        criterion,
        "polynomial.sum_at_7",
        checked(
            || polynomial_binary_eval(0, &left, &right, 7).unwrap(),
            "150".to_owned(),
        ),
        poly::sum(),
    );
    pair(
        criterion,
        "polynomial.difference_at_7",
        checked(
            || polynomial_binary_eval(1, &left, &right, 7).unwrap(),
            "90".to_owned(),
        ),
        poly::difference(),
    );
    pair(
        criterion,
        "polynomial.product_at_7",
        checked(
            || polynomial_binary_eval(2, &left, &right, 7).unwrap(),
            "3600".to_owned(),
        ),
        poly::product(),
    );
    pair(
        criterion,
        "polynomial.monic_remainder_at_7",
        checked(
            || polynomial_binary_eval(3, &left, &poly::DIVISOR, 7).unwrap(),
            "70".to_owned(),
        ),
        poly::remainder(),
    );
    pair(
        criterion,
        "polynomial.composition_at_7",
        checked(
            || polynomial_binary_eval(4, &left, &right, 7).unwrap(),
            "21924".to_owned(),
        ),
        poly::composition(),
    );
    pair(
        criterion,
        "polynomial.second_derivative_at_7",
        checked(
            || polynomial_derivative_eval(&left, 2, 7).unwrap(),
            "30".to_owned(),
        ),
        poly::second_derivative(),
    );
    pair(
        criterion,
        "polynomial.shared_factor_resultant",
        checked(
            || polynomial_resultant(&left, &right).unwrap(),
            "0".to_owned(),
        ),
        poly::shared_factor_resultant(),
    );
    pair(
        criterion,
        "polynomial.cubic_discriminant",
        || {
            let value = polynomial_discriminant(&left).unwrap();
            assert_eq!(value, "4");
            value
        },
        cubic_benchmark::discriminant(),
    );
    pair(
        criterion,
        "polynomial.gcd_degree",
        checked(|| polynomial_gcd_degree(&left, &right), 2),
        poly::gcd_degree(),
    );
    pair(
        criterion,
        "polynomial.square_free_degree",
        checked(|| polynomial_square_free_degree(&poly::REPEATED), 2),
        poly::square_free_degree(POLICY),
    );
    pair(
        criterion,
        "polynomial.sturm_total",
        || {
            let count = polynomial_root_count(&left).unwrap();
            assert_eq!(count, RealRootCount::Finite(3));
            count
        },
        cubic_benchmark::total(POLICY),
    );
    pair(
        criterion,
        "polynomial.sturm_closed_1_2",
        || {
            let count = polynomial_root_count_interval(&left, 1, 2).unwrap();
            assert_eq!(count, RealRootCount::Finite(2));
            count
        },
        cubic_benchmark::closed_interval(POLICY),
    );
    pair(
        criterion,
        "polynomial.isolate_cubic",
        || {
            let intervals = polynomial_root_interval_projections(&left).unwrap();
            assert_eq!(intervals.len(), 3);
            for (i, &[lower, upper]) in intervals.iter().enumerate() {
                assert!(lower.is_finite() && upper.is_finite());
                for root in 1..=3 {
                    let witness = root as f64;
                    assert_eq!(lower <= witness && witness <= upper, root == i + 1);
                }
            }
            intervals
        },
        cubic_benchmark::isolation(POLICY),
    );

    pair(
        criterion,
        "bivariate.difference_at_3_7",
        checked(
            || bivariate_eval(&poly::DIFFERENCE, 2, 2, 3, 7).unwrap(),
            "4".to_owned(),
        ),
        poly::bivariate_value(),
    );
    pair(
        criterion,
        "bivariate.eliminate_second_at_7",
        checked(
            || {
                bivariate_resultant_eval(true, &poly::DIFFERENCE, &poly::SUM_MINUS_ONE, 2, 2, 7)
                    .unwrap()
            },
            "13".to_owned(),
        ),
        poly::bivariate_resultant(),
    );
}

/// Require all five cells in the six-site fan and a certified Rust receipt.
fn triangulation_benchmarks(criterion: &mut Criterion) {
    pair(
        criterion,
        "triangulation.delaunay_complex.checked",
        planar_benchmark::native_delaunay,
        planar_benchmark::delaunay(POLICY),
    );
}

/// Register the comparison families in campaign order on a single
/// Criterion instance configured from the command line.
pub fn benches() {
    let mut criterion: Criterion<_> = Criterion::default().configure_from_args();
    scalar_benchmarks(&mut criterion);
    linear_algebra_benchmarks(&mut criterion);
    relation_benchmarks(&mut criterion);
    geometry_2d_benchmarks(&mut criterion);
    geometry_3d_benchmarks(&mut criterion);
    polynomial_benchmarks(&mut criterion);
    triangulation_benchmarks(&mut criterion);
}

/// Run the group and generate the final summary using the same CLI settings
/// as Criterion's standard entry point.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
