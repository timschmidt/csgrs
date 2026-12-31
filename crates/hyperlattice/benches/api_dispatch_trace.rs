//! One-pass dispatch reports for four public Hyperlattice API families.
//!
//! Cargo requires the hyperreal-dispatch-trace feature for this harness-free
//! target. It executes box construction, planar algebra, Cartesian point helpers
//! and projective incidence algebra once each, including fixture construction.
//! Each case checks the fixed results and selected dispatch counts before any
//! report is written. Structural Real equality suffices for these rational
//! fixtures. No sign policy, certainty receipt, timer or Criterion run is involved.
//! Counts include internal calls and cannot establish complete API coverage.
//!
//! Recording is current-thread-only. Each case resets and drains that thread's
//! counters, but does not reset scalar caches or establish a cold process. The
//! fixed fixtures provide no independent work/memory limit or cancellation input.
//! Lossy point exports are explicitly exercised alongside exact construction;
//! label-based correlation categories do not certify numeric error or fidelity.
//!
//! Publication of api_dispatch_trace.md in the working directory requires
//! an exact --bench argument. The flags --help, --list and --test or presence
//! of HYPERLATTICE_SKIP_BENCHMARK_REPORTS suppress the write. All invocations
//! still run the checks. Benchmark filters do not select individual workloads.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::hint::black_box;
use std::io;
use std::path::Path;

use hyperlattice::{
    Aabb, Axis2, Displacement2Facts, HomogeneousLine3, HomogeneousPoint3, Orient2Facts, Point2,
    Point3, PointSharedScaleView, ProductSum2Facts, ProductTerm2Facts, ProjectivePlane3, Rational,
    Real, RealExactSetFacts, SymbolicDependencyMask,
    ZeroKnowledge::{NonZero, Zero},
};
use hyperreal::dispatch_trace::TraceSnapshot;
use perf_atlas::benchmark_report::{metadata_only_invocation, write_snapshot};

/// Synthetic workload marker excluded from the nonempty-dispatch assertion and
/// Dependency Dispatch column, but retained in the report's detailed path table.
const MARKER_LAYER: &str = "hyperlattice-api-benchmark";

/// Construct an exact signed-integer Real through Rational, including its trace work.
fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Construct an exact rational Real for aggregation and retained-point fixtures.
///
/// Panics for a zero denominator; all callers here supply positive denominators.
/// Numerator/denominator reduction and scalar conversion are inside recording when
/// this helper is called by one of the workloads.
fn frac(numerator: i64, denominator: u64) -> Real {
    Rational::fraction(numerator, denominator)
        .expect("trace fraction denominator is nonzero")
        .into()
}

/// Check every path in a selected layer against sorted (operation, path, count) rows.
///
/// The recorder merges equal labels before sorting. Comparing the whole layer
/// also catches extra calls. Other layers can vary with scalar features and caches.
fn assert_paths(trace: &TraceSnapshot, layer: &str, expected: &[(&str, &str, u64)]) {
    let actual: Vec<_> = trace
        .dispatch
        .iter()
        .filter(|entry| entry.layer == layer)
        .map(|entry| (entry.operation, entry.path, entry.count))
        .collect();
    assert_eq!(actual, expected, "{layer} dispatch changed");
}

/// Record one workload and run its returned result checks after draining the trace.
///
/// The workload can inspect borrowed views and plain metadata inline. It returns
/// a closure retaining the scalar results so building and comparing the expected
/// rationals cannot contribute to the snapshot. The marker must occur once and
/// there must also be non-marker activity or a rational temporary. Each caller
/// checks its own dispatch paths before returning to the report writer.
///
/// Reset and drain discard any enclosing thread counters. The recording guard
/// restores the previous flag on unwind, but a workload panic skips the drain.
/// Assertion failures propagate. No nested work or allocation budget is imposed.
fn trace_case<Check: FnOnce()>(
    name: &'static str,
    workload: impl FnOnce() -> Check,
) -> TraceSnapshot {
    hyperreal::dispatch_trace::reset();
    let check = hyperreal::dispatch_trace::with_recording(|| {
        hyperreal::dispatch_trace::record(MARKER_LAYER, name, "recorded-workload");
        workload()
    });
    let snapshot = hyperreal::dispatch_trace::take_trace();
    assert_paths(&snapshot, MARKER_LAYER, &[(name, "recorded-workload", 1)]);
    let dependency_dispatch = snapshot
        .dispatch
        .iter()
        .filter(|entry| entry.layer != MARKER_LAYER)
        .map(|entry| entry.count)
        .sum::<u64>();
    assert!(
        dependency_dispatch > 0 || snapshot.rational.temporary_rationals > 0,
        "{name} recorded no lattice/dependency dispatch or rational work"
    );
    black_box(check)();
    snapshot
}

/// Trace planar expression construction and fact helpers on a 3-4 right triangle.
///
/// Uses a=(0,0), b=(3,0), c=(0,4). Displacement a-to-b is (3,0); the signed product
/// sum, wedge and orientation expressions are 12; positive product sum and dot are
/// zero. Also checks the squared lengths and support packets. Axis-aligned
/// displacements exercise sparse products without cancellation or unknown signs.
fn trace_algebra2() -> TraceSnapshot {
    let trace = trace_case("algebra2_exact_helpers_and_facts", || {
        let a = [r(0), r(0)];
        let b = [r(3), r(0)];
        let c = [r(0), r(4)];
        let ab = [&a[0], &a[1]];
        let bb = [&b[0], &b[1]];
        let cb = [&c[0], &c[1]];

        let displacement = hyperlattice::displacement2(ab, bb);
        let delta = hyperlattice::displacement2_facts(ab, bb);
        let term = hyperlattice::product_term2_facts([&displacement[0], &displacement[1]]);
        let sum = hyperlattice::product_sum2_facts([[&b[0], &c[1]], [&b[1], &c[0]]]);
        let orientation = hyperlattice::orient2_expr_facts(ab, bb, cb);
        let signed =
            hyperlattice::signed_product_sum2([true, false], [[&b[0], &c[1]], [&b[1], &c[0]]]);
        let positive = hyperlattice::positive_product_sum2([[&b[0], &c[0]], [&b[1], &c[1]]]);
        let wedge = hyperlattice::wedge2(bb, cb);
        let dot = hyperlattice::dot2(bb, cb);
        let norm = hyperlattice::squared_norm2(bb);
        let distance = hyperlattice::squared_distance2(bb, cb);
        let determinant = hyperlattice::orient2_expr(ab, bb, cb);

        move || {
            let horizontal = Displacement2Facts {
                component_zero: [NonZero, Zero],
                known_axis: Some(Axis2::X),
                known_zero: false,
            };
            let vertical = Displacement2Facts {
                component_zero: [Zero, NonZero],
                known_axis: Some(Axis2::Y),
                known_zero: false,
            };
            let products = ProductSum2Facts {
                term_zero: [NonZero, Zero],
            };
            assert_eq!(displacement, [r(3), r(0)]);
            assert_eq!(delta, horizontal);
            assert_eq!(
                term,
                ProductTerm2Facts {
                    factor_zero: [NonZero, Zero],
                    term_zero: Zero
                }
            );
            assert_eq!(sum, products);
            assert_eq!(
                orientation,
                Orient2Facts {
                    ab: horizontal,
                    ac: vertical,
                    determinant_terms: products,
                    known_zero: Some(false),
                }
            );
            assert_eq!(signed, r(12));
            assert_eq!(positive, r(0));
            assert_eq!(wedge, r(12));
            assert_eq!(dot, r(0));
            assert_eq!(norm, r(9));
            assert_eq!(distance, r(25));
            assert_eq!(determinant, r(12));
        }
    });
    assert_paths(
        &trace,
        "hyperlattice_algebra2",
        &[
            ("helper", "displacement2", 7),
            ("helper", "displacement2-facts", 1),
            ("helper", "dot2", 1),
            ("helper", "orient2-expr", 1),
            ("helper", "orient2-expr-facts", 1),
            ("helper", "positive-product-sum2", 4),
            ("helper", "product-sum2-facts", 2),
            ("helper", "product-term2-facts", 5),
            ("helper", "signed-product-sum2", 7),
            ("helper", "squared-distance2", 1),
            ("helper", "squared-norm2", 2),
            ("helper", "wedge2", 2),
        ],
    );
    trace
}

/// Check the integer grid and sign counts of a nonempty coordinate packet.
/// Zero count follows from the supplied length and signed counts.
fn assert_integer_facts(facts: RealExactSetFacts, len: usize, positive: usize, negative: usize) {
    assert_eq!(facts.len, len);
    assert!(facts.has_integer_grid_schedule());
    assert!(facts.shared_denominator);
    assert_eq!(facts.known_positive_count, positive);
    assert_eq!(facts.known_negative_count, negative);
    assert_eq!(facts.known_nonzero_count, positive + negative);
    assert_eq!(facts.known_zero_count, len - positive - negative);
    assert_eq!(facts.unknown_zero_count, 0);
}

/// Require the two or three positive integer lanes in their original borrowed order.
/// Pointer identity checks the borrowing contract only. Values are checked separately.
fn assert_dense_view<const N: usize>(view: Option<PointSharedScaleView<'_, N>>, lanes: [&Real; N]) {
    let view = view.expect("integer coordinates share denominator one");
    for (actual, expected) in view.coordinates().into_iter().zip(lanes) {
        assert!(std::ptr::eq(actual, expected));
    }
    let facts = view.facts();
    assert_integer_facts(facts.exact, N, N, 0);
    assert_eq!(facts.known_zero_mask, 0);
    assert_eq!(facts.known_nonzero_mask, (1 << N) - 1);
    assert_eq!(facts.unknown_zero_mask, 0);
}

/// Trace exact point ingress, explicit lossy exports, aggregation and subtraction.
///
/// Builds 2D points (1,2)/(3,4) and 3D points (1,2,3)/(4,5,6) from finite f64/f32
/// literals, unwrapping ingress. These integers are exactly representable; the
/// general conversion contract retains each finite float's exact binary value.
/// Exercises borrowed/owned vector conversion, half-way interpolation, centroid,
/// weighted_sum with weights (1,2), shared-scale views and structural facts.
/// Checks unnormalized weighted sums and all three borrowed differences on the
/// same retained operands. The trace aggregates the three calls without separating
/// cold and warm paths. Lossy exports here only exercise representable integers.
fn trace_points() -> TraceSnapshot {
    let trace = trace_case("point_construction_facts_and_aggregation", || {
        let p2 = Point2::try_from_f64_array([1.0, 2.0]).expect("finite point2 input");
        let q2 = Point2::try_from_f32_array([3.0, 4.0]).expect("finite point2 input");
        let export2 = Point2::to_f64_array_lossy(&p2);
        let narrow2 = Point2::to_f32_array_lossy(&q2);
        let borrowed2 = Point2::to_vector(&p2);
        let owned2 = Point2::into_vector(q2.clone());
        let lerp2 = Point2::lerp(&p2, &q2, &frac(1, 2));
        let centroid2 = Point2::centroid(&[p2.clone(), q2.clone()]);
        let weighted2 = Point2::weighted_sum(&[p2.clone(), q2.clone()], &[r(1), r(2)]);
        assert_dense_view(Point2::shared_scale_view(&p2), [&p2.x, &p2.y]);
        let facts2 = Point2::structural_facts(&p2);

        let p3 = Point3::try_from_f64_array([1.0, 2.0, 3.0]).expect("finite point3 input");
        let q3 = Point3::try_from_f32_array([4.0, 5.0, 6.0]).expect("finite point3 input");
        let export3 = Point3::to_f64_array_lossy(&p3);
        let narrow3 = Point3::to_f32_array_lossy(&q3);
        let borrowed3 = Point3::to_vector(&p3);
        let owned3 = Point3::into_vector(q3.clone());
        let lerp3 = Point3::lerp(&p3, &q3, &frac(1, 2));
        let centroid3 = Point3::centroid(&[p3.clone(), q3.clone()]);
        let weighted3 = Point3::weighted_sum(&[p3.clone(), q3.clone()], &[r(1), r(2)]);
        assert_dense_view(Point3::shared_scale_view(&p3), [&p3.x, &p3.y, &p3.z]);
        let facts3 = Point3::structural_facts(&p3);

        let retained_left = Point3::new(frac(5, 7), frac(-11, 13), frac(17, 19));
        let retained_right = Point3::new(frac(-23, 29), frac(31, 37), frac(-41, 43));
        let differences: [_; 3] = std::array::from_fn(|_| &retained_left - &retained_right);

        move || {
            assert_eq!(export2, Some([1.0, 2.0]));
            assert_eq!(narrow2, Some([3.0, 4.0]));
            assert_eq!(borrowed2.0, [r(1), r(2)]);
            assert_eq!(owned2.0, [r(3), r(4)]);
            assert_eq!(lerp2, Point2::new(r(2), r(3)));
            assert_eq!(centroid2, Some(Point2::new(r(2), r(3))));
            assert_eq!(weighted2, Some(Point2::new(r(7), r(10))));
            assert_integer_facts(facts2.exact, 2, 2, 0);
            assert_eq!(facts2.known_nonzero_mask, 0b11);
            assert_eq!(facts2.known_zero_mask | facts2.unknown_zero_mask, 0);
            assert_eq!(facts2.one_mask, 1);
            assert_eq!(facts2.symbolic_dependencies, SymbolicDependencyMask::NONE);
            assert_eq!(facts2.known_axis_index, None);
            assert!(!facts2.known_zero);

            assert_eq!(export3, Some([1.0, 2.0, 3.0]));
            assert_eq!(narrow3, Some([4.0, 5.0, 6.0]));
            assert_eq!(borrowed3.0, [r(1), r(2), r(3)]);
            assert_eq!(owned3.0, [r(4), r(5), r(6)]);
            assert_eq!(lerp3, Point3::new(frac(5, 2), frac(7, 2), frac(9, 2)));
            assert_eq!(
                centroid3,
                Some(Point3::new(frac(5, 2), frac(7, 2), frac(9, 2)))
            );
            assert_eq!(weighted3, Some(Point3::new(r(9), r(12), r(15))));
            assert_integer_facts(facts3.exact, 3, 3, 0);
            assert_eq!(facts3.known_nonzero_mask, 0b111);
            assert_eq!(facts3.known_zero_mask | facts3.unknown_zero_mask, 0);
            assert_eq!(facts3.one_mask, 1);
            assert_eq!(facts3.symbolic_dependencies, SymbolicDependencyMask::NONE);
            assert_eq!(facts3.known_axis_index, None);
            assert!(!facts3.known_zero);

            for difference in differences {
                assert_eq!(
                    difference.0,
                    [frac(306, 203), frac(-810, 481), frac(1510, 817)]
                );
            }
        }
    });
    assert_paths(
        &trace,
        "hyperlattice_point",
        &[
            ("constructor", "point2-from-f32-array", 1),
            ("constructor", "point2-from-f64-array", 1),
            ("constructor", "point3-from-f32-array", 1),
            ("constructor", "point3-from-f64-array", 1),
            ("export", "point2-to-f32-array-lossy", 1),
            ("export", "point2-to-f64-array-lossy", 1),
            ("export", "point3-to-f32-array-lossy", 1),
            ("export", "point3-to-f64-array-lossy", 1),
            ("method", "point2-centroid", 1),
            ("method", "point2-lerp", 1),
            ("method", "point2-weighted-sum", 1),
            ("method", "point3-centroid", 1),
            ("method", "point3-lerp", 1),
            ("method", "point3-weighted-sum", 1),
            ("query", "point-shared-scale-view-from-coordinates", 2),
            ("query", "point2-structural-facts", 1),
            ("query", "point3-structural-facts", 1),
        ],
    );
    assert_eq!(
        trace.path_count("rational", "linear", "retained-difference"),
        3
    );
    trace
}

/// Trace homogeneous intersection algebra for x=2, y=3 and z=4 planes.
///
/// Three-plane cofactors give (2,3,4,1); affine conversion is explicitly expected
/// to succeed. Requests coordinates/facts and incidence with x=2. The x/y plane
/// intersection has direction (0,0,1) and moment (3,-2,0); its z=4 intersection is
/// constructed both through the method and free-function entry points. Incidence
/// must vanish for both point-plane expressions. This finite fixture tests the
/// stored representative, without handling dependent planes or points at infinity.
fn trace_projective() -> TraceSnapshot {
    let trace = trace_case("projective_plane_line_and_point_algebra", || {
        let px = ProjectivePlane3::new(Point3::new(r(1), r(0), r(0)), r(-2));
        let py = ProjectivePlane3::new(Point3::new(r(0), r(1), r(0)), r(-3));
        let pz = ProjectivePlane3::new(Point3::new(r(0), r(0), r(1)), r(-4));

        let point = hyperlattice::intersect_three_planes(&px, &py, &pz);
        let coordinates = HomogeneousPoint3::coordinates(&point);
        for (actual, expected) in coordinates
            .into_iter()
            .zip([&point.x, &point.y, &point.z, &point.w])
        {
            assert!(std::ptr::eq(actual, expected));
        }
        let point_facts = HomogeneousPoint3::coordinate_facts(&point);
        let affine = HomogeneousPoint3::to_affine_point(&point)
            .expect("orthogonal trace planes meet at a finite point");
        let incidence = HomogeneousPoint3::plane_expression(&point, &px);

        let line = hyperlattice::intersect_two_planes(&px, &py);
        let line_facts = HomogeneousLine3::coordinate_facts(&line);
        let hit = HomogeneousLine3::intersect_plane(&line, &pz);
        let free_hit = hyperlattice::intersect_homogeneous_line_plane(&line, &pz);
        let free_incidence = hyperlattice::homogeneous_point_plane_expression(&point, &px);

        move || {
            let expected = HomogeneousPoint3 {
                x: r(2),
                y: r(3),
                z: r(4),
                w: r(1),
            };
            assert_eq!(point, expected);
            assert_integer_facts(point_facts, 4, 4, 0);
            assert_eq!(affine, Point3::new(r(2), r(3), r(4)));
            assert_eq!(incidence, r(0));
            assert_eq!(line.direction, Point3::new(r(0), r(0), r(1)));
            assert_eq!(line.moment, Point3::new(r(3), r(-2), r(0)));
            assert_integer_facts(line_facts, 6, 2, 1);
            assert_eq!(hit, expected);
            assert_eq!(free_hit, expected);
            assert_eq!(free_incidence, r(0));
        }
    });
    assert_paths(
        &trace,
        "hyperlattice_projective",
        &[
            ("affine-point", "exact-unit-weight", 1),
            ("three-plane-intersection", "expanded-fallback", 1),
        ],
    );
    trace
}

/// Trace degenerate origin bounds and a box from (-1,-2,-3) to (1,2,3).
///
/// Both constructors merely retain corners; origin is not a canonical empty-set
/// sentinel. Check both corners and the scalar constructors. There is no Aabb
/// event and this workload does not test ordering, containment or set validity.
fn trace_aabb() -> TraceSnapshot {
    let trace = trace_case("aabb_construction", || {
        let origin = Aabb::origin();
        let bounds = Aabb::new(
            Point3::new(r(-1), r(-2), r(-3)),
            Point3::new(r(1), r(2), r(3)),
        );
        move || {
            let zero = Point3 {
                x: r(0),
                y: r(0),
                z: r(0),
            };
            assert_eq!(origin.mins, zero);
            assert_eq!(origin.maxs, zero);
            assert_eq!(
                [bounds.mins.x, bounds.mins.y, bounds.mins.z],
                [r(-1), r(-2), r(-3)]
            );
            assert_eq!(
                [bounds.maxs.x, bounds.maxs.y, bounds.maxs.z],
                [r(1), r(2), r(3)]
            );
        }
    });
    assert_paths(
        &trace,
        "real",
        &[("constructor", "rational", 6), ("constructor", "zero", 1)],
    );
    trace
}

/// Render supplied snapshots and overwrite a working-directory Markdown report.
///
/// Returns before rendering on metadata, smoke and non-benchmark invocations
/// or if HYPERLATTICE_SKIP_BENCHMARK_REPORTS exists, even empty. Otherwise
/// emits rows in BTreeMap key order. Dependency Dispatch excludes the marker layer.
/// The selected correlation columns use Hyperreal's label heuristics, while rational
/// columns use recorded counters. These categories can overlap and are neither a
/// cost partition nor correctness certificates. Unlike Dependency Dispatch, the
/// correlation classifier includes the marker: its layer counts as linear algebra,
/// and its workload name can also match other categories. The detailed table retains
/// every supplied dispatch entry, including markers, in snapshot order. Snapshots taken
/// by trace_case are sorted by layer/operation/path by the recorder.
///
/// The output contains no timestamp, revision, actual build feature configuration, numerical
/// outcomes or timing samples. Labels are inserted without Markdown escaping; the
/// current fixed workload/dispatch labels are controlled by the implementation.
/// The shared snapshot writer follows existing symlinks, preserves target
/// permissions and stages the complete report before replacement. Publication
/// errors propagate to the caller. Concurrent writers need separate output
/// directories to retain each run.
fn write_report(rows: &BTreeMap<&'static str, TraceSnapshot>) -> io::Result<()> {
    if std::env::var_os("HYPERLATTICE_SKIP_BENCHMARK_REPORTS").is_some()
        || metadata_only_invocation()
    {
        return Ok(());
    }

    let mut out = String::from(
        "# Hyperlattice Public-Family Dispatch Trace\n\n\
Generated by `cargo bench --bench api_dispatch_trace --features hyperreal-dispatch-trace`. Each workload runs once outside Criterion. The driver checks fixed results and selected path counts before writing this report. Use `mathbench` for timings.\n\n\
## Correlation Summary\n\n\
| Workload | Dependency Dispatch | Linear Algebra | Exact Reducers | Approximation | Rational Temporaries | Rational Reductions | Rational GCDs |\n\
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n",
    );
    for (name, trace) in rows {
        let summary = trace.correlation_summary();
        let dependency_dispatch = trace
            .dispatch
            .iter()
            .filter(|entry| entry.layer != MARKER_LAYER)
            .map(|entry| entry.count)
            .sum::<u64>();
        writeln!(
            out,
            "| `{name}` | {dependency_dispatch} | {} | {} | {} | {} | {} | {} |",
            summary.linear_algebra_events,
            summary.exact_reducer_events,
            summary.approximation_events,
            trace.rational.temporary_rationals,
            trace.rational.reductions,
            trace.rational.gcds,
        )
        .expect("writing to String cannot fail");
    }

    out.push_str(
        "\n## Dispatch Paths\n\n\
| Workload | Layer | Operation | Path | Count |\n\
| --- | --- | --- | --- | ---: |\n",
    );
    for (name, trace) in rows {
        for entry in &trace.dispatch {
            writeln!(
                out,
                "| `{name}` | `{}` | `{}` | `{}` | {} |",
                entry.layer, entry.operation, entry.path, entry.count,
            )
            .expect("writing to String cannot fail");
        }
    }
    write_snapshot(Path::new("api_dispatch_trace.md"), &out)
}

/// Execute all four trace families in array order, then write their sorted report.
///
/// Runs Aabb, planar algebra, points and projective algebra exactly once each on
/// the calling thread. Any workload/assertion panic prevents report creation;
/// skipping reports still runs every workload. BTreeMap keys determine output
/// order. A publication failure produces a nonzero process exit status.
fn main() -> io::Result<()> {
    let rows = BTreeMap::from([
        ("aabb_construction", trace_aabb()),
        ("algebra2_exact_helpers_and_facts", trace_algebra2()),
        ("point_construction_facts_and_aggregation", trace_points()),
        (
            "projective_plane_line_and_point_algebra",
            trace_projective(),
        ),
    ]);
    write_report(&rows)
}
