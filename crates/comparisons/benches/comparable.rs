//! Criterion latency comparisons for the default operation families.
//! The benchmark group runs the registration functions below. Some
//! pairs capture different amounts of work, including result conversion.
//! Vector, matrix, relation and triangle fixtures check their expected answers on each call.

use exactcore_hyper_comparison::real_benchmark::REAL_BENCHMARKS;
use std::cmp::Ordering;

use criterion::Criterion;
use exactcore_hyper_comparison::complex_benchmark::COMPLEX_BENCHMARKS;
use exactcore_hyper_comparison::linear::{InverseCheck, bareiss_inverse_projection};
use exactcore_hyper_comparison::linear_benchmark::LINEAR_PROJECTIONS;
use exactcore_hyper_comparison::lines::{
    Line2IntersectionProjection, line2_intersection_projection,
};
use exactcore_hyper_comparison::matrix_benchmark::{self as matrices, matrix3, matrix4};
use exactcore_hyper_comparison::metrics::{
    circle2_point_excess_projection, circle2_segment_excess_sign, disk2_gap_projection,
    disk2_line_gap_sign, line2_point_distance_projection, line3_point_distance_projection,
    plane3_point_distance_projection, point2_distance_projection, point3_distance_projection,
    segment2_point_distance_projection, segment3_point_distance_projection,
};
use exactcore_hyper_comparison::rational_benchmark::RATIONAL_BENCHMARKS;
use exactcore_hyper_comparison::vector_benchmark::{self as vectors, VECTOR_PROJECTIONS};
use exactcore_hyper_comparison::{
    RELATION_BENCHMARKS, TriangleBenchmark, cubic_benchmark, determinant_benchmark as checks,
    determinants::{
        determinant2_projection, determinant3_projection, incircle2, orientation2, orientation3,
    },
    polynomial::{self, Binary, Degree, Eliminate, RealRootCount},
};
use hyperlattice::Point3;
use hyperlimit::{Plane3, PredicatePolicy, point_plane_value};
use hyperreal::Real;

/// Allow the −512 terminal where supported. Individual outcomes can carry weaker
/// certainty than an exact result, so running a fixture alone proves no accuracy claim.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Shared timing and retained-fixture setup.
mod support;
use exactcore_hyper_comparison::{planar_benchmark, polynomial_benchmark as poly};
use support::{checked, pair};

/// Implementation suffix used by Criterion and both analysis tiers.
const HYPER_LABEL: &str = "hyper";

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

/// Time exact fraction arithmetic, checked real projections on small fractions,
/// constants, sign refinement of sin(1/3) to −128 and certified integer rounding.
/// Some oracle calls include text or floating-point conversion.
fn scalar_benchmarks(criterion: &mut Criterion) {
    for query in RATIONAL_BENCHMARKS {
        pair(
            criterion,
            query.id(),
            || query.oracle(),
            query.hyper_runner(),
        );
    }

    for query in REAL_BENCHMARKS {
        pair(
            criterion,
            query.id(),
            || query.oracle(),
            query.hyper_runner(),
        );
    }
}

/// Exercise rational complex arithmetic, integer vectors of dimensions two
/// through four and square matrices of orders three and four. Inverse cases
/// require a completed inverse and two exact products on each path.
fn linear_algebra_benchmarks(criterion: &mut Criterion) {
    for query in COMPLEX_BENCHMARKS {
        pair(
            criterion,
            query.id(),
            || query.oracle(),
            query.hyper_runner(),
        );
    }

    for query in VECTOR_PROJECTIONS {
        pair(
            criterion,
            query.id(),
            || query.oracle(),
            query.hyper_runner(),
        );
    }

    for query in LINEAR_PROJECTIONS {
        pair(
            criterion,
            query.id(),
            || query.oracle(),
            query.hyper_runner(),
        );
    }

    let left2 = vectors::LEFT2;
    let right2 = vectors::RIGHT2;
    pair(
        criterion,
        "vector2.wedge_projection",
        checked(
            || determinant2_projection([0, 0, left2[0], left2[1], right2[0], right2[1]]).unwrap(),
            61.,
        ),
        checks::wedge(),
    );

    let left3m = matrices::LEFT3;
    let a3m = matrix3(left3m);
    pair(
        criterion,
        "matrix3.inverse_products",
        checked(
            || bareiss_inverse_projection(&left3m).unwrap().inverse_check,
            InverseCheck::Verified,
        ),
        || matrices::inverse_products3(&a3m),
    );

    let left4m = matrices::LEFT4;
    let a4m = matrix4(left4m);
    pair(
        criterion,
        "matrix4.inverse_products",
        checked(
            || bareiss_inverse_projection(&left4m).unwrap().inverse_check,
            InverseCheck::Verified,
        ),
        || matrices::inverse_products4(&a4m),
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
    let triangle = checks::TRIANGLE;
    let a = p2(0, 0);
    let b = p2(13, 2);
    let query = p2(3, 17);
    pair(
        criterion,
        "geometry2.orientation.checked",
        checked(|| orientation2(triangle).unwrap(), 1),
        checks::turn(POLICY),
    );
    pair(
        criterion,
        "geometry2.determinant_projection",
        checked(|| determinant2_projection(triangle).unwrap(), 215.),
        checks::area(),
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
        "geometry2.incircle.checked",
        checked(|| incircle2(checks::CIRCLE_QUERY).unwrap(), 1),
        checks::incircle(POLICY),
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
            (direction.wedge(&(&query - &a)).abs() / direction.magnitude().unwrap()).unwrap()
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
                .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .expect("integer projection sign")
                != Ordering::Greater
            {
                offset.magnitude().unwrap()
            } else if projection
                .certified_cmp_until(&direction.norm_squared(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .expect("integer projection extent")
                != Ordering::Less
            {
                (&query - &b).magnitude().unwrap()
            } else {
                (direction.wedge(&offset).abs() / direction.magnitude().unwrap()).unwrap()
            }
        },
    );
}

/// Measure orientation, signed tetrahedral determinant, spatial distances
/// and checked triangle contacts.
fn geometry_3d_benchmarks(criterion: &mut Criterion) {
    let tetrahedron = checks::TETRAHEDRON;
    let a = p3(0, 0, 0);
    let b = p3(13, 2, 1);
    let c = p3(3, 17, -2);
    pair(
        criterion,
        "geometry3.orientation.checked",
        checked(|| orientation3(tetrahedron).unwrap(), -1),
        checks::orientation(POLICY),
    );
    pair(
        criterion,
        "geometry3.determinant_projection",
        checked(|| determinant3_projection(tetrahedron).unwrap(), -4146.),
        checks::volume(),
    );

    let plane = Plane3 {
        normal: p3(0, 0, 1),
        offset: r(0),
    };
    pair(
        criterion,
        "geometry3.point_distance",
        || point3_distance_projection([0, 0, 0, 3, 4, 12]).unwrap(),
        || (&p3(0, 0, 0) - &p3(3, 4, 12)).magnitude().unwrap(),
    );
    pair(
        criterion,
        "geometry3.line_point_distance",
        || line3_point_distance_projection([0, 0, 0, 13, 2, 1, 3, 17, -2]).unwrap(),
        || {
            let direction = &b - &a;
            (direction.cross(&(&c - &a)).magnitude().unwrap() / direction.magnitude().unwrap())
                .unwrap()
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
                .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .expect("integer projection sign")
                != Ordering::Greater
            {
                offset.magnitude().unwrap()
            } else if projection
                .certified_cmp_until(&direction.norm_squared(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .expect("integer projection extent")
                != Ordering::Less
            {
                (&c - &b).magnitude().unwrap()
            } else {
                (direction.cross(&offset).magnitude().unwrap() / direction.magnitude().unwrap())
                    .unwrap()
            }
        },
    );
    pair(
        criterion,
        "geometry3.plane_point_distance",
        || plane3_point_distance_projection([0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, 12]).unwrap(),
        || {
            (point_plane_value(&plane, &p3(3, 4, 12)).abs()
                / plane.normal.to_vector().magnitude().unwrap())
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
        pair(
            criterion,
            id,
            query.oracle_runner(),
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
        checked(|| polynomial::eval(&left, 7).unwrap(), "120".to_owned()),
        poly::evaluate(),
    );
    pair(
        criterion,
        "polynomial.sum_at_7",
        checked(
            || polynomial::binary_eval(Binary::Add, &left, &right, 7).unwrap(),
            "150".to_owned(),
        ),
        poly::sum(),
    );
    pair(
        criterion,
        "polynomial.difference_at_7",
        checked(
            || polynomial::binary_eval(Binary::Subtract, &left, &right, 7).unwrap(),
            "90".to_owned(),
        ),
        poly::difference(),
    );
    pair(
        criterion,
        "polynomial.product_at_7",
        checked(
            || polynomial::binary_eval(Binary::Multiply, &left, &right, 7).unwrap(),
            "3600".to_owned(),
        ),
        poly::product(),
    );
    pair(
        criterion,
        "polynomial.monic_remainder_at_7",
        checked(
            || polynomial::binary_eval(Binary::PseudoRemainder, &left, &poly::DIVISOR, 7).unwrap(),
            "70".to_owned(),
        ),
        poly::remainder(),
    );
    pair(
        criterion,
        "polynomial.composition_at_7",
        checked(
            || polynomial::binary_eval(Binary::Compose, &left, &right, 7).unwrap(),
            "21924".to_owned(),
        ),
        poly::composition(),
    );
    pair(
        criterion,
        "polynomial.second_derivative_at_7",
        checked(
            || polynomial::derivative_eval(&left, 2, 7).unwrap(),
            "30".to_owned(),
        ),
        poly::second_derivative(),
    );
    pair(
        criterion,
        "polynomial.shared_factor_resultant",
        checked(
            || polynomial::resultant(&left, &right).unwrap(),
            "0".to_owned(),
        ),
        poly::shared_factor_resultant(),
    );
    pair(
        criterion,
        "polynomial.cubic_discriminant",
        || {
            let value = polynomial::discriminant_proxy(&left).unwrap();
            assert_eq!(value, "4");
            value
        },
        cubic_benchmark::discriminant(),
    );
    pair(
        criterion,
        "polynomial.gcd_degree",
        checked(
            || polynomial::gcd_degree(&left, &right).unwrap(),
            Degree::Finite(2),
        ),
        poly::gcd_degree(),
    );
    pair(
        criterion,
        "polynomial.square_free_degree",
        checked(
            || polynomial::square_free_degree(&poly::REPEATED).unwrap(),
            Degree::Finite(2),
        ),
        poly::square_free_degree(POLICY),
    );
    pair(
        criterion,
        "polynomial.sturm_total",
        || {
            let count = polynomial::root_count(&left).unwrap();
            assert_eq!(count, RealRootCount::Finite(3));
            count
        },
        cubic_benchmark::total(POLICY),
    );
    pair(
        criterion,
        "polynomial.sturm_closed_1_2",
        || {
            let count = polynomial::root_count_interval(&left, 1, 2).unwrap();
            assert_eq!(count, RealRootCount::Finite(2));
            count
        },
        cubic_benchmark::closed_interval(POLICY),
    );
    pair(
        criterion,
        "polynomial.isolate_cubic",
        || {
            let intervals = polynomial::root_interval_projections(&left).unwrap();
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
            || polynomial::bivariate_eval(&poly::DIFFERENCE, 2, 2, 3, 7).unwrap(),
            "4".to_owned(),
        ),
        poly::bivariate_value(),
    );
    pair(
        criterion,
        "bivariate.eliminate_second_at_7",
        checked(
            || {
                polynomial::bivariate_resultant_eval(
                    Eliminate::Y,
                    &poly::DIFFERENCE,
                    &poly::SUM_MINUS_ONE,
                    2,
                    2,
                    7,
                )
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
