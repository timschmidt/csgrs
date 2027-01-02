//! Exercise exact polynomial and rational spline construction, native span materialization,
//! differential evaluation, knot edits, degree elevation and interpolation. The large
//! cubic fixture also checks its midpoint against homogeneous de Boor evaluation.
//! Set `HYPERCURVE_BENCH_NURBS_ONLY` to run just that fixture.

#[path = "../tests/support/mod.rs"]
mod support;
use crate::support::IntoCertified;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{Curve2, NurbsCurve2, Point2, PolynomialSplineCurve2, PredicatePolicy, Real};

/// Embed an integer exactly in the benchmark’s scalar field.
fn r(value: i32) -> Real {
    value.into()
}

/// Form an affine point in the integer fixture grid.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Construct an exact ratio with a nonzero fixture denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).expect("benchmark denominator is nonzero")
}

/// Materialize native fragments on a unified carrier and require the expected
/// number of nonempty parameter intervals before reporting the count.
fn fragment_count(
    curve: impl TryInto<Curve2, Error = hypercurve::CurveError>,
    policy: &PredicatePolicy,
    expected: usize,
) -> usize {
    let curve = curve.try_into().unwrap();
    let count = crate::support::under(policy, || curve.native_bezier_fragments())
        .expect("benchmark spline decomposition remains exact")
        .into_certified()
        .len();
    assert_eq!(count, expected);
    count
}

/// Read the control count, defaulting to 256 and clamping to the cubic fixture’s index range.
fn large_nurbs_control_count() -> usize {
    std::env::var("HYPERCURVE_BENCH_NURBS_CONTROLS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(256)
        .clamp(4, i32::MAX as usize)
}

/// Read the large workload repetition count, defaulting to 50 and enforcing at least one.
fn large_nurbs_iterations() -> u32 {
    std::env::var("HYPERCURVE_BENCH_NURBS_ITERATIONS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(50)
        .max(1)
}

/// Build an open clamped cubic with positive weights cycling from one to five,
/// integer breaks and ordinates given by the wrapped index product modulo 31, shifted by −15.
fn large_nurbs_inputs(control_count: usize) -> (Vec<Point2>, Vec<Real>, Vec<Real>) {
    let controls = (0..control_count)
        .map(|index| {
            let x = i32::try_from(index).unwrap();
            let y = i32::try_from(index.wrapping_mul(17) % 31).unwrap() - 15;
            p(x, y)
        })
        .collect();
    let weights = (0..control_count)
        .map(|index| r(i32::try_from(index % 5 + 1).unwrap()))
        .collect();
    let domain_end = i32::try_from(control_count - 3).unwrap();
    let knots = std::iter::repeat_n(r(0), 4)
        .chain((1..domain_end).map(r))
        .chain(std::iter::repeat_n(r(domain_end), 4))
        .collect();
    (controls, weights, knots)
}

/// Independently evaluate the midpoint of the clamped cubic fixture. Three de Boor
/// steps combine the four active homogeneous controls before a single affine division.
/// All knot differences used here straddle the selected nonempty unit span.
fn large_nurbs_midpoint(
    controls: &[Point2],
    weights: &[Real],
    knots: &[Real],
    parameter: &Real,
) -> Point2 {
    let first = (controls.len() - 3) / 2;
    let mut net: [[Real; 3]; 4] = std::array::from_fn(|j| {
        let i = first + j;
        [
            controls[i].x() * &weights[i],
            controls[i].y() * &weights[i],
            weights[i].clone(),
        ]
    });
    for step in 1..=3 {
        for j in (step..=3).rev() {
            let i = first + j;
            let alpha = ((parameter - &knots[i]) / (&knots[i + 4 - step] - &knots[i])).unwrap();
            net[j] = std::array::from_fn(|axis| {
                &net[j - 1][axis] + &alpha * (&net[j][axis] - &net[j - 1][axis])
            });
        }
    }
    let [x, y, w] = &net[3];
    Point2::new((x / w).unwrap(), (y / w).unwrap())
}

/// Time fresh construction plus native fragments and repeated midpoint queries on
/// one prepared carrier. Check both exact coordinates on every timed evaluation.
fn bench_large_nurbs() {
    let control_count = large_nurbs_control_count();
    let iterations = large_nurbs_iterations();
    let (controls, weights, knots) = large_nurbs_inputs(control_count);

    let started = Instant::now();
    let mut cold_checksum = 0_u64;
    for _ in 0..iterations {
        let curve =
            NurbsCurve2::try_new(3, controls.clone(), weights.clone(), knots.clone()).unwrap();
        cold_checksum += black_box(fragment_count(
            curve,
            &PredicatePolicy::STRICT,
            control_count - 3,
        )) as u64;
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_large_cold_decomposition_{control_count}_controls: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={cold_checksum}",
        elapsed / iterations
    );

    let domain_end = i32::try_from(control_count - 3).unwrap();
    let parameter = q(domain_end, 2);
    let expected = large_nurbs_midpoint(&controls, &weights, &knots, &parameter);
    let curve = NurbsCurve2::try_new(3, controls, weights, knots).unwrap();
    assert_eq!(curve.point_at(&parameter).unwrap(), expected);
    let started = Instant::now();
    for _ in 0..iterations {
        let point = black_box(curve.point_at(&parameter).unwrap());
        assert_eq!(point, expected);
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_large_cached_evaluation_{control_count}_controls: {iterations} iterations in {elapsed:?} ({:?}/iter), verified_points={iterations}",
        elapsed / iterations
    );
}

/// Run the fixed cold and warm workloads followed by the configurable cubic, or
/// run only the latter when the large-fixture selector is present.
/// The uniform cubic loop solves from prepared point vectors. The
/// centripetal loop includes cloning and permits the approximate terminal
/// but requires a certified fit on each iteration. Both checksum control
/// counts. The final clone loop only reads an already fitted carrier.
fn main() {
    if std::env::var_os("HYPERCURVE_BENCH_NURBS_ONLY").is_some() {
        bench_large_nurbs();
        return;
    }

    let policy = PredicatePolicy::STRICT;
    let spline = || {
        crate::support::under(&policy, || {
            PolynomialSplineCurve2::try_new(
                3,
                vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
                vec![r(0), r(0), r(0), r(0), r(1), r(2), r(2), r(2), r(2)],
            )
        })
        .expect("benchmark spline operation remains exact")
        .into_certified()
    };

    let iterations = 20_000_u32;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        let curve = spline();
        checksum += black_box(fragment_count(curve, &policy, 2));
    }
    let elapsed = started.elapsed();
    println!(
        "polynomial_spline_cold_construction_and_decomposition: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );

    let cached_polynomial = crate::support::under(&policy, || {
        PolynomialSplineCurve2::try_new(
            3,
            vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
            vec![r(0), r(0), r(0), r(0), r(1), r(2), r(2), r(2), r(2)],
        )
    })
    .expect("benchmark polynomial spline is valid")
    .into_certified();
    fragment_count(cached_polynomial.clone(), &policy, 2);
    let started = Instant::now();
    let mut cached_polynomial_checksum = 0_usize;
    for _ in 0..iterations {
        cached_polynomial_checksum += black_box(fragment_count(
            cached_polynomial.clone(),
            &PredicatePolicy::STRICT,
            2,
        ));
    }
    let elapsed = started.elapsed();
    println!(
        "polynomial_spline_cached_top_level_query: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={cached_polynomial_checksum}",
        elapsed / iterations
    );

    let promoted_polynomial = Curve2::try_from(cached_polynomial).unwrap();
    assert_eq!(
        promoted_polynomial.native_bezier_fragments().unwrap().len(),
        2
    );
    let started = Instant::now();
    let mut promotion_checksum = 0_usize;
    for _ in 0..iterations {
        promotion_checksum += black_box(
            promoted_polynomial
                .native_bezier_fragments()
                .expect("polynomial promotion remains exact")
                .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "polynomial_spline_cached_native_promotion: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={promotion_checksum}",
        elapsed / iterations
    );

    let rational = || {
        crate::support::under(&policy, || {
            NurbsCurve2::try_new(
                2,
                vec![p(0, 0), p(2, 4), p(4, 4), p(6, 0)],
                vec![r(1), r(2), r(4), r(1)],
                vec![r(0), r(0), r(0), r(1), r(2), r(2), r(2)],
            )
        })
        .expect("benchmark spline operation remains exact")
        .into_certified()
    };
    let started = Instant::now();
    let mut rational_checksum = 0_usize;
    for _ in 0..iterations {
        let curve = rational();
        rational_checksum += black_box(fragment_count(curve, &policy, 2));
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_quadratic_cold_construction_and_decomposition: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={rational_checksum}",
        elapsed / iterations
    );

    let rational_cubic = || {
        crate::support::under(&policy, || {
            NurbsCurve2::try_new(
                3,
                vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
                vec![r(1), r(2), r(4), r(8), r(16)],
                vec![r(0), r(0), r(0), r(0), r(1), r(2), r(2), r(2), r(2)],
            )
        })
        .expect("benchmark spline operation remains exact")
        .into_certified()
    };
    let started = Instant::now();
    let mut rational_cubic_checksum = 0_usize;
    for _ in 0..iterations {
        let curve = rational_cubic();
        rational_cubic_checksum += black_box(fragment_count(curve, &policy, 2));
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cubic_cold_construction_and_decomposition: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={rational_cubic_checksum}",
        elapsed / iterations
    );

    let equal_weight_rational_cubic = || {
        crate::support::under(&policy, || {
            NurbsCurve2::try_new(
                3,
                vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
                vec![r(5), r(5), r(5), r(5), r(5)],
                vec![r(0), r(0), r(0), r(0), r(1), r(2), r(2), r(2), r(2)],
            )
        })
        .expect("benchmark spline operation remains exact")
        .into_certified()
    };
    let started = Instant::now();
    let mut native_checksum = 0_usize;
    for _ in 0..iterations {
        let curve = equal_weight_rational_cubic();
        native_checksum += black_box(fragment_count(curve, &policy, 2));
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_equal_weight_cubic_cold_construction_decomposition_and_promotion: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={native_checksum}",
        elapsed / iterations
    );

    let started = Instant::now();
    let mut general_native_checksum = 0_usize;
    for _ in 0..iterations {
        let curve = rational_cubic();
        let owned = curve.native_subcurves().unwrap();
        assert_eq!(owned.len(), 2);
        general_native_checksum += black_box(owned.len());
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cubic_cold_construction_and_owned_native_subcurves: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={general_native_checksum}",
        elapsed / iterations
    );

    let cached_nurbs = crate::support::under(&policy, || {
        NurbsCurve2::try_new(
            3,
            vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
            vec![r(1), r(2), r(4), r(8), r(16)],
            vec![r(0), r(0), r(0), r(0), r(1), r(2), r(2), r(2), r(2)],
        )
    })
    .expect("benchmark NURBS is valid")
    .into_certified();
    assert_eq!(cached_nurbs.native_subcurves().unwrap().len(), 2);
    let started = Instant::now();
    let mut cached_checksum = 0_usize;
    for _ in 0..iterations {
        let native = cached_nurbs
            .native_subcurves()
            .expect("general rational cubic remains native");
        cached_checksum += black_box(native.len());
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cached_top_level_queries: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={cached_checksum}",
        elapsed / iterations
    );

    let parameter = (r(1) / r(2)).expect("two is nonzero");
    crate::support::under(&PredicatePolicy::STRICT, || {
        cached_nurbs.point_at(&parameter)
    })
    .expect("initial rational evaluation remains exact");
    let started = Instant::now();
    let mut evaluation_count = 0_u32;
    for _ in 0..iterations {
        black_box(
            crate::support::under(&PredicatePolicy::STRICT, || {
                cached_nurbs.point_at(&parameter)
            })
            .expect("cached rational evaluation remains exact"),
        );
        evaluation_count += 1;
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cached_general_rational_evaluation: {iterations} iterations in {elapsed:?} ({:?}/iter), count={evaluation_count}",
        elapsed / iterations
    );

    crate::support::under(&PredicatePolicy::STRICT, || {
        cached_nurbs.derivative_at(&parameter)
    })
    .expect("initial rational derivative remains exact");
    let started = Instant::now();
    let mut derivative_count = 0_u32;
    for _ in 0..iterations {
        black_box(
            crate::support::under(&PredicatePolicy::STRICT, || {
                cached_nurbs.derivative_at(&parameter)
            })
            .expect("cached rational derivative remains exact"),
        );
        derivative_count += 1;
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cached_general_rational_derivative: {iterations} iterations in {elapsed:?} ({:?}/iter), count={derivative_count}",
        elapsed / iterations
    );

    let started = Instant::now();
    let mut higher_derivative_count = 0_usize;
    for _ in 0..iterations {
        higher_derivative_count += black_box(
            cached_nurbs
                .derivatives_at(&parameter, 3)
                .expect("cached higher rational derivatives remain exact")
                .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cached_general_rational_derivatives_1_through_3: {iterations} iterations in {elapsed:?} ({:?}/iter), count={higher_derivative_count}",
        elapsed / iterations
    );

    let periodic_controls = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
    let periodic_weights = vec![r(1), r(2), r(3), r(4)];
    let periodic_knots = (0..=4).map(r).collect::<Vec<_>>();
    let construction_iterations = 2_000_u32;
    let started = Instant::now();
    let mut periodic_construction_checksum = 0_usize;
    for _ in 0..construction_iterations {
        let curve = crate::support::under(&policy, || {
            NurbsCurve2::try_new_periodic(
                2,
                periodic_controls.clone(),
                periodic_weights.clone(),
                periodic_knots.clone(),
            )
        })
        .expect("periodic benchmark NURBS is valid")
        .into_certified();
        periodic_construction_checksum +=
            black_box(curve.homogeneous_controls().len() + curve.knots().len());
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_periodic_exact_construction: {construction_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={periodic_construction_checksum}",
        elapsed / construction_iterations
    );

    let periodic = crate::support::under(&policy, || {
        NurbsCurve2::try_new_periodic(2, periodic_controls, periodic_weights, periodic_knots)
    })
    .expect("periodic benchmark NURBS is valid")
    .into_certified();
    let wrapped_parameter = r(4_000_000) + q(1, 2);
    crate::support::under(&PredicatePolicy::STRICT, || {
        periodic.point_at_wrapped(&wrapped_parameter)
    })
    .expect("large periodic parameter wraps exactly");
    let started = Instant::now();
    let mut periodic_evaluation_count = 0_u32;
    for _ in 0..iterations {
        black_box(
            crate::support::under(&PredicatePolicy::STRICT, || {
                periodic.point_at_wrapped(&wrapped_parameter)
            })
            .expect("cached periodic evaluation remains exact"),
        );
        periodic_evaluation_count += 1;
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cached_large_periodic_evaluation: {iterations} iterations in {elapsed:?} ({:?}/iter), count={periodic_evaluation_count}",
        elapsed / iterations
    );

    let refinement_source = || {
        crate::support::under(&policy, || {
            NurbsCurve2::try_new(
                2,
                vec![p(0, 0), p(2, 4), p(4, 0)],
                vec![r(1), r(2), r(1)],
                vec![r(0), r(0), r(0), r(2), r(2), r(2)],
            )
        })
        .expect("refinement benchmark NURBS is valid")
        .into_certified()
    };
    let refinement_iterations = 2_000_u32;
    let cold_batch_inputs = (0..refinement_iterations)
        .map(|_| refinement_source())
        .collect::<Vec<_>>();
    let started = Instant::now();
    let mut batch_refinement_checksum = 0_usize;
    for curve in &cold_batch_inputs {
        batch_refinement_checksum += black_box(
            crate::support::under(&policy, || curve.insert_knots(vec![r(1), r(1)]))
                .unwrap()
                .into_certified()
                .homogeneous_controls()
                .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cold_batch_knot_refinement: {refinement_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={batch_refinement_checksum}",
        elapsed / refinement_iterations
    );

    let cold_sequential_inputs = (0..refinement_iterations)
        .map(|_| refinement_source())
        .collect::<Vec<_>>();
    let started = Instant::now();
    let mut sequential_refinement_checksum = 0_usize;
    for curve in &cold_sequential_inputs {
        sequential_refinement_checksum += black_box(
            crate::support::under(&policy, || {
                crate::support::under(&policy, || curve.insert_knot(r(1)))
                    .unwrap()
                    .into_certified()
                    .insert_knot(r(1))
            })
            .unwrap()
            .into_certified()
            .homogeneous_controls()
            .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_cold_sequential_knot_refinement: {refinement_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={sequential_refinement_checksum}",
        elapsed / refinement_iterations
    );

    let retained_refinement = refinement_source();
    crate::support::under(&policy, || {
        retained_refinement.insert_knots(vec![r(1), r(1)])
    })
    .unwrap();
    let started = Instant::now();
    let mut retained_refinement_checksum = 0_usize;
    for _ in 0..iterations {
        retained_refinement_checksum += black_box(
            crate::support::under(&policy, || {
                retained_refinement.insert_knots(vec![r(1), r(1)])
            })
            .unwrap()
            .into_certified()
            .homogeneous_controls()
            .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_retained_batch_knot_refinement: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={retained_refinement_checksum}",
        elapsed / iterations
    );

    let removal_knot = q(1, 2);
    let removal_source = || {
        crate::support::under(&policy, || {
            refinement_source().insert_knot(removal_knot.clone())
        })
        .expect("removal benchmark refinement remains exact")
        .into_certified()
    };
    let removal_inputs = (0..refinement_iterations)
        .map(|_| removal_source())
        .collect::<Vec<_>>();
    let started = Instant::now();
    let mut removal_checksum = 0_usize;
    for curve in &removal_inputs {
        removal_checksum += black_box(
            crate::support::under(&policy, || curve.remove_knot(removal_knot.clone()))
                .unwrap()
                .into_certified()
                .expect("inserted benchmark knot is removable")
                .homogeneous_controls()
                .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_exact_knot_removal_proof: {refinement_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={removal_checksum}",
        elapsed / refinement_iterations
    );

    let retained_removal = removal_source();
    crate::support::under(&policy, || {
        retained_removal.remove_knot(removal_knot.clone())
    })
    .unwrap()
    .into_certified()
    .expect("inserted benchmark knot is removable");
    let started = Instant::now();
    let mut retained_removal_checksum = 0_usize;
    for _ in 0..iterations {
        retained_removal_checksum += black_box(
            crate::support::under(&policy, || {
                retained_removal.remove_knot(removal_knot.clone())
            })
            .unwrap()
            .into_certified()
            .expect("retained benchmark knot is removable")
            .homogeneous_controls()
            .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_retained_knot_removal_proof: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={retained_removal_checksum}",
        elapsed / iterations
    );

    let elevation_source = || {
        crate::support::under(&policy, || {
            NurbsCurve2::try_new(
                3,
                vec![p(0, 0), p(1, 3), p(3, 3), p(5, 3), p(6, 0)],
                vec![r(1), r(2), r(4), r(8), r(16)],
                vec![r(0), r(0), r(0), r(0), r(1), r(2), r(2), r(2), r(2)],
            )
        })
        .expect("degree-elevation benchmark NURBS is valid")
        .into_certified()
    };
    let elevated_curve_inputs = (0..1_000).map(|_| elevation_source()).collect::<Vec<_>>();
    let started = Instant::now();
    let mut elevated_curve_checksum = 0_usize;
    for curve in &elevated_curve_inputs {
        let elevated = crate::support::under(&policy, || curve.elevated_to_degree(6))
            .unwrap()
            .into_certified();
        elevated_curve_checksum += black_box(
            elevated.homogeneous_controls().len() + elevated.knots().len() + elevated.degree(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_exact_continuity_preserving_degree_elevation: {} curves in {elapsed:?} ({:?}/curve), checksum={elevated_curve_checksum}",
        elevated_curve_inputs.len(),
        elapsed / u32::try_from(elevated_curve_inputs.len()).unwrap()
    );

    let retained_elevated_curve = elevation_source();
    crate::support::under(&policy, || retained_elevated_curve.elevated_to_degree(6)).unwrap();
    let started = Instant::now();
    let mut retained_elevated_curve_checksum = 0_usize;
    for _ in 0..iterations {
        let elevated =
            crate::support::under(&policy, || retained_elevated_curve.elevated_to_degree(6))
                .unwrap()
                .into_certified();
        retained_elevated_curve_checksum += black_box(elevated.homogeneous_controls().len());
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_retained_continuity_preserving_degree_elevation: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={retained_elevated_curve_checksum}",
        elapsed / iterations
    );

    let interpolation_points = vec![p(0, 0), p(1, 4), p(4, 3), p(6, 0)];
    let interpolation_inputs = (0..1_000)
        .map(|_| interpolation_points.clone())
        .collect::<Vec<_>>();
    let started = Instant::now();
    let mut interpolation_checksum = 0_usize;
    for points in interpolation_inputs {
        let curve = crate::support::under(&policy, || NurbsCurve2::interpolate_uniform(3, points))
            .unwrap()
            .into_certified();
        interpolation_checksum += black_box(curve.homogeneous_controls().len());
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_exact_global_interpolation: 1000 curves in {elapsed:?} ({:?}/curve), checksum={interpolation_checksum}",
        elapsed / 1_000
    );

    let symbolic_interpolation_points = vec![p(0, 0), p(1, 0), p(3, 0), p(6, 0)];
    let symbolic_policy = PredicatePolicy::APPROXIMATE_512;
    crate::support::under(&symbolic_policy, || {
        NurbsCurve2::interpolate_centripetal(2, symbolic_interpolation_points.clone())
    })
    .unwrap()
    .into_certified();
    let symbolic_interpolation_count = 100_u32;
    let started = Instant::now();
    let mut symbolic_interpolation_checksum = 0_usize;
    for _ in 0..symbolic_interpolation_count {
        let curve = crate::support::under(&symbolic_policy, || {
            NurbsCurve2::interpolate_centripetal(2, symbolic_interpolation_points.clone())
        })
        .unwrap()
        .into_certified();
        symbolic_interpolation_checksum += black_box(curve.homogeneous_controls().len());
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_exact_symbolic_centripetal_interpolation: {symbolic_interpolation_count} curves in {elapsed:?} ({:?}/curve), checksum={symbolic_interpolation_checksum}",
        elapsed / symbolic_interpolation_count
    );

    let retained_interpolation = crate::support::under(&policy, || {
        NurbsCurve2::interpolate_uniform(3, interpolation_points)
    })
    .unwrap()
    .into_certified();
    let started = Instant::now();
    let mut retained_interpolation_checksum = 0_usize;
    for _ in 0..iterations {
        let replay = retained_interpolation.clone();
        retained_interpolation_checksum += black_box(replay.homogeneous_controls().len());
    }
    let elapsed = started.elapsed();
    println!(
        "nurbs_clone_interpolated_curve: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={retained_interpolation_checksum}",
        elapsed / iterations
    );

    bench_large_nurbs();
}
