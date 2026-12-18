//! Manual comparative offset workloads. Each mode returns a nonzero count
//! for its expected nonempty output or control. A zero signals a failed
//! construction or missing output. The count checks detect incomplete or
//! inconsistent runs. They cannot establish geometric equivalence between
//! exact regions and the binary64 comparison polylines.

use super::{
    BezierAlgebraicChord2, BezierAlgebraicChordAxisDirection2,
    BezierAlgebraicCuspSemicircleChordIntersections2, BezierAlgebraicCuspSemicircleFragment2,
    BezierAlgebraicCuspSemicirclePairIntersections2,
    BezierAlgebraicCuspSemicircleParallelIntersections2, BezierAlgebraicCuspSemicircleParameter2,
    BezierAlgebraicCuspSemicircleRationalIntersections2, BezierAlgebraicParameter2,
    BezierParameter2, BezierSplitFragment2, BezierSubcurve2, Classification,
    CurveBoundaryInteriorSide2, CurveContext, CurveParameterRange2, CurvePoint2, CurveRegion2,
    CurveRegionBoundaryLoop2, CurveRegionLoopRole, FillRule, LineSeg2, Point2, QuadraticBezier2,
    RationalBezier2, RationalQuadraticBezier2, Real, Similarity2, algebraic_parameter,
    region_parameter, synthetic_reducible_cusp_semicircle,
};
use crate::test_support::certified;
use cavalier_contours::polyline::{PlineSource, PlineSourceMut as _, Polyline};
use std::hint::black_box;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// An undecided contact or fragment prevents building the benchmark input.
/// The corresponding construction mode records zero and reports incomplete.
fn fixture_value<T>(classification: Classification<T>) -> Option<T> {
    match classification {
        Classification::Decided(value) => Some(value),
        Classification::Uncertain(_) => None,
    }
}

/// A disabled operation still needs the same retained input as the
/// measured operation. Count that input without running geometry.
fn prebuilt_control(region: &Option<CurveRegion2>) -> usize {
    usize::from(black_box(region).is_some())
}

/// An absent prebuilt region cannot supply a matched control.
#[test]
fn disabled_control_requires_its_fixture() {
    assert_eq!(prebuilt_control(&None), 0);
    assert_eq!(prebuilt_control(&Some(CurveRegion2::empty())), 1);
}

/// Require a certified region before using its fragment count as a sample.
fn fragment_count(result: crate::CurveOutcome<CurveRegion2>) -> usize {
    certified(result)
        .boundary_loops()
        .iter()
        .map(|boundary| boundary.fragments().len())
        .sum()
}

/// Require every call to reproduce the nonzero preflight count. Keep all
/// iterations even on a mismatch. Only timed samples contribute to the XOR
/// checksum, which can cancel for both successful and failed runs.
fn measure(
    mut operation: impl FnMut() -> usize,
    warmups: u64,
    iterations: u64,
) -> (bool, Duration, usize) {
    assert!(iterations > 0);
    let expected = operation();
    let mut complete = expected != 0;
    for _ in 0..warmups {
        complete &= black_box(operation()) == expected;
    }
    let started = Instant::now();
    let mut checksum = 0;
    for _ in 0..iterations {
        let sample = black_box(operation());
        complete &= sample == expected;
        checksum ^= sample;
    }
    (complete, started.elapsed(), checksum)
}

/// Keep the checkpoint fields common to all five drivers. Counts are
/// compared within a mode, never across representations or operations.
fn report(name: &str, mode: &str, warmups: u64, iterations: u64, operation: impl FnMut() -> usize) {
    let (complete, elapsed, checksum) = measure(operation, warmups, iterations);
    println!(
        "{name} mode={mode} complete={complete} iterations={iterations} elapsed_ns={} ns_per_iter={:.3} checksum={checksum}",
        elapsed.as_nanos(),
        elapsed.as_secs_f64() * 1.0e9 / iterations as f64,
    );
}

/// Two lost results can cancel in XOR. Exercise preflight, warmup and
/// each timed slot independently, including a changed nonzero count.
#[test]
fn completion_requires_every_sample() {
    for (samples, expected, checksum) in [
        ([2, 2, 2, 2], true, 0),
        ([0, 0, 0, 0], false, 0),
        ([0, 2, 2, 2], false, 0),
        ([2, 0, 2, 2], false, 0),
        ([2, 2, 0, 2], false, 2),
        ([2, 2, 2, 0], false, 2),
        ([2, 2, 0, 0], false, 0),
        ([2, 2, 3, 3], false, 0),
    ] {
        let mut calls = samples.into_iter();
        let (complete, _, sum) = measure(|| calls.next().unwrap(), 1, 2);
        assert_eq!(calls.next(), None);
        assert_eq!((complete, sum), (expected, checksum), "{samples:?}");
    }
}

/// Time offset or similarity for a split, mapped or unsplit circle and its controls.
pub(super) fn correlated_circle_partition() {
    let policy = CurveContext::STRICT;
    let half = r!(1 / 2);
    let region = |partition: &str| {
        let upper = synthetic_reducible_cusp_semicircle((3, 4), ((2, 3), (4, 5)), &policy);
        let mut fragments = Vec::new();
        if partition != "unsplit" {
            let cut = if partition == "mapped" {
                let rotated =
                    synthetic_reducible_cusp_semicircle((1, 4), ((1, 5), (1, 3)), &policy)
                        .transform_similarity(
                            &Similarity2::try_from_real_affine(
                                Real::zero(),
                                Real::from(-1_i8),
                                Real::one(),
                                Real::zero(),
                                Real::zero(),
                                Real::from(5_i8),
                            )
                            .unwrap(),
                        )
                        .unwrap();
                let Classification::Decided(
                    BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(overlap),
                ) = upper.pair_intersections(&rotated, &policy).unwrap()
                else {
                    panic!("benchmark selected circles must overlap");
                };
                overlap.first_start_parameter()
            } else {
                assert_eq!(partition, "exact");
                BezierAlgebraicCuspSemicircleParameter2::Exact(half.clone())
            };
            for (start, end) in [
                (
                    BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()),
                    cut.clone(),
                ),
                (
                    cut,
                    BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()),
                ),
            ] {
                let Classification::Decided(fragment) =
                    BezierAlgebraicCuspSemicircleFragment2::try_new(
                        upper.clone(),
                        start,
                        end,
                        false,
                        &policy,
                    )
                    .unwrap()
                else {
                    panic!("benchmark mapped circle partition must be ordered");
                };
                fragments.push(BezierSplitFragment2::AlgebraicCuspSemicircle(fragment));
            }
        } else {
            fragments.push(BezierSplitFragment2::AlgebraicCuspSemicircle(
                BezierAlgebraicCuspSemicircleFragment2::full(upper.clone(), &policy),
            ));
        }
        fragments.push(BezierSplitFragment2::AlgebraicCuspSemicircle(
            BezierAlgebraicCuspSemicircleFragment2::full(upper.complementary_half(), &policy),
        ));
        CurveRegion2::try_new_with_loop_topology(
            vec![CurveRegionBoundaryLoop2::new(fragments, &policy).unwrap()],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .unwrap()
    };

    let mode =
        std::env::var("HYPERCURVE_MAPPED_CIRCLE_BENCH_MODE").unwrap_or_else(|_| "mapped".into());
    let iterations = std::env::var("HYPERCURVE_MAPPED_CIRCLE_BENCH_ITERS")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(64);
    let warmups = std::env::var("HYPERCURVE_MAPPED_CIRCLE_BENCH_WARMUP")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(1);

    let transform = Similarity2::try_from_real_affine(
        Real::zero(),
        Real::from(-2_i8),
        Real::from(2_i8),
        Real::zero(),
        Real::from(5_i8),
        Real::from(-3_i8),
    )
    .unwrap();
    let source = match mode.as_str() {
        "mapped" | "disabled" | "transform_mapped" | "transform_disabled" => Some(region("mapped")),
        "exact_partition" | "transform_exact_partition" => Some(region("exact")),
        "unsplit" | "transform_unsplit" => Some(region("unsplit")),
        "transformed_mapped" | "transformed_disabled" => Some(certified(
            region("mapped")
                .transform_similarity_with_policy(&transform, &policy)
                .unwrap(),
        )),
        "transformed_exact_partition" => Some(certified(
            region("exact")
                .transform_similarity_with_policy(&transform, &policy)
                .unwrap(),
        )),
        "transformed_unsplit" => Some(certified(
            region("unsplit")
                .transform_similarity_with_policy(&transform, &policy)
                .unwrap(),
        )),
        "cavalier"
        | "cavalier_transform"
        | "cavalier_transformed_offset"
        | "cavalier_transform_offset" => None,
        _ => panic!("unknown HYPERCURVE_MAPPED_CIRCLE_BENCH_MODE={mode:?}"),
    };
    let mut cavalier = Polyline::new_closed();
    cavalier.add(1.0, 0.0, 1.0);
    cavalier.add(-1.0, 0.0, 1.0);
    let transform_cavalier = || {
        let mut transformed = Polyline::new_closed();
        for vertex in cavalier.iter_vertexes() {
            transformed.add(5.0 - 2.0 * vertex.y, -3.0 + 2.0 * vertex.x, vertex.bulge);
        }
        transformed
    };
    let transformed_cavalier = (mode == "cavalier_transformed_offset").then(transform_cavalier);

    let operation = || match mode.as_str() {
        "mapped" | "exact_partition" | "unsplit" => source
            .as_ref()
            .unwrap()
            .offset_with_policy(half.clone(), &crate::OffsetCornerStyle2::Round, &policy)
            .map_or(0, fragment_count),
        "transformed_mapped" | "transformed_exact_partition" | "transformed_unsplit" => source
            .as_ref()
            .unwrap()
            .offset_with_policy(Real::one(), &crate::OffsetCornerStyle2::Round, &policy)
            .map_or(0, fragment_count),
        "transform_mapped" | "transform_exact_partition" | "transform_unsplit" => source
            .as_ref()
            .unwrap()
            .transform_similarity_with_policy(&transform, &policy)
            .map_or(0, fragment_count),
        "disabled" | "transformed_disabled" | "transform_disabled" => {
            source.as_ref().unwrap().boundary_loops().len()
        }
        "cavalier" => cavalier
            .parallel_offset(black_box(-0.5))
            .iter()
            .map(PlineSource::vertex_count)
            .sum(),
        "cavalier_transform" => transform_cavalier().vertex_count(),
        "cavalier_transformed_offset" => transformed_cavalier
            .as_ref()
            .unwrap()
            .parallel_offset(black_box(-1.0))
            .iter()
            .map(PlineSource::vertex_count)
            .sum(),
        "cavalier_transform_offset" => transform_cavalier()
            .parallel_offset(black_box(-1.0))
            .iter()
            .map(PlineSource::vertex_count)
            .sum(),
        _ => unreachable!(),
    };
    report(
        "correlated_circle_partition_offset",
        &mode,
        warmups,
        iterations,
        operation,
    );
}

/// Time selected caps built from rational cuts or one or two analytic parallels.
pub(super) fn nonendpoint_rational_mapped_cap() {
    let policy = CurveContext::STRICT;
    let semicircle = synthetic_reducible_cusp_semicircle((3, 4), ((2, 3), (4, 5)), &policy);
    let rational_quarter = |reflected: bool| {
        let x = if reflected {
            Real::from(-1_i8)
        } else {
            Real::one()
        };
        RationalBezier2::from(
            RationalQuadraticBezier2::try_new(
                Point2::new(x.clone(), Real::zero()),
                Point2::new(x, Real::one()),
                Point2::new(Real::zero(), Real::one()),
                Real::one(),
                Real::one(),
                Real::from(2_i8),
            )
            .unwrap(),
        )
    };
    let algebraic_cut = algebraic_parameter(vec![r!(-1 / 2), Real::zero(), Real::one()]);
    let mapped_cut = |carrier: &RationalBezier2| {
        let Classification::Decided(BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped {
            overlaps,
            contacts: unexpected_contacts,
        }) = semicircle
            .rational_intersections(carrier, &crate::CurveParameterRange2::unit(), &policy)
            .unwrap()
        else {
            panic!("the benchmark rational carrier must overlap the selected circle");
        };
        assert!(unexpected_contacts.is_empty(), "unexpected contacts");
        let [overlap] = overlaps.as_slice() else {
            panic!("the benchmark rational carrier must retain one selected cell");
        };
        let Classification::Decided(cut) = overlap
            .cusp_parameter_for_other(&region_parameter(algebraic_cut.clone()), &policy)
            .unwrap()
        else {
            panic!("the benchmark rational cut must remain mapped");
        };
        cut
    };
    let start = mapped_cut(&rational_quarter(false));
    let end = mapped_cut(&rational_quarter(true));
    let Classification::Decided(arc) = BezierAlgebraicCuspSemicircleFragment2::try_new(
        semicircle.clone(),
        start,
        end.clone(),
        false,
        &policy,
    )
    .unwrap() else {
        panic!("the benchmark mapped cuts must bound a selected-circle arc");
    };
    let Classification::Decided(Some(chord_end)) =
        arc.endpoint_point_evidence(true, &policy).unwrap()
    else {
        panic!("the benchmark arc start must retain exact point evidence");
    };
    let Classification::Decided(Some(chord_start)) =
        arc.endpoint_point_evidence(false, &policy).unwrap()
    else {
        panic!("the benchmark arc end must retain exact point evidence");
    };
    let chord = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        chord_start,
        chord_end,
        BezierAlgebraicChordAxisDirection2::PositiveX,
        &policy,
    );
    let boundary = CurveRegionBoundaryLoop2::new(
        vec![
            BezierSplitFragment2::AlgebraicCuspSemicircle(arc),
            BezierSplitFragment2::AlgebraicChord(chord),
        ],
        &policy,
    )
    .unwrap();
    let cap = CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![FillRule::NonZero],
        vec![CurveBoundaryInteriorSide2::Left],
    )
    .unwrap();

    let analytic_source = RationalBezier2::from(
        RationalQuadraticBezier2::try_new(
            Point2::new(Real::from(2_i8), Real::zero()),
            Point2::new(Real::from(2_i8), Real::from(2_i8)),
            Point2::new(Real::zero(), Real::from(2_i8)),
            Real::one(),
            Real::one(),
            Real::from(2_i8),
        )
        .unwrap(),
    );
    let analytic_parallel = analytic_source.parallel_left(Real::one()).unwrap();
    assert!(analytic_parallel.data.certified_ph_offset.set(None).is_ok());
    let Classification::Decided(BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
        overlaps: parallel_overlaps,
        contacts: unexpected_contacts,
    }) = semicircle
        .parallel_intersections(
            &analytic_parallel,
            &CurveParameterRange2::unit(),
            None,
            &policy,
        )
        .unwrap()
    else {
        panic!("the benchmark analytic carrier must overlap the selected circle");
    };
    assert!(unexpected_contacts.is_empty(), "unexpected contacts");
    let [parallel_overlap] = parallel_overlaps.as_slice() else {
        panic!("the benchmark analytic carrier must retain one selected cell");
    };
    let Classification::Decided(parallel_start) = parallel_overlap
        .cusp_parameter_for_other(&region_parameter(algebraic_cut.clone()), &policy)
        .unwrap()
    else {
        panic!("the benchmark analytic cut must remain mapped");
    };
    let Classification::Decided(parallel_arc) = BezierAlgebraicCuspSemicircleFragment2::try_new(
        semicircle.clone(),
        parallel_start.clone(),
        end,
        false,
        &policy,
    )
    .unwrap() else {
        panic!("the benchmark analytic and rational cuts must bound a selected-circle arc");
    };

    // Preserve the same reflected radius-two circle through a distinct
    // positive homogeneous gauge. Its inward analytic parallel is the
    // left half of the selected unit circle, but its speed root differs
    // from the right carrier above.
    let left_gauged = RationalBezier2::try_new(
        vec![
            Point2::new(Real::from(-2_i8), Real::zero()),
            Point2::new(Real::from(-2_i8), Real::one()),
            Point2::new(r!(-4 / 3), Real::from(2_i8)),
            Point2::new(Real::zero(), Real::from(2_i8)),
        ],
        vec![Real::one(), r!(4 / 3), Real::from(2_i8), Real::from(4_i8)],
    )
    .map(|curve| {
        curve.with_implicit_quadratic_conic(
            Arc::new([
                Real::one(),
                Real::zero(),
                Real::one(),
                Real::zero(),
                Real::zero(),
                Real::from(-4_i8),
            ]),
            analytic_source.retained_circular_conic().cloned(),
        )
    })
    .unwrap();
    let reversed_left_parallel = left_gauged
        .parallel_left(Real::from(-1_i8))
        .unwrap()
        .reversed();
    assert!(
        reversed_left_parallel
            .data
            .certified_ph_offset
            .set(None)
            .is_ok()
    );
    let Classification::Decided(BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
        overlaps: left_overlaps,
        contacts: unexpected_contacts,
    }) = semicircle
        .parallel_intersections(
            &reversed_left_parallel,
            &CurveParameterRange2::unit(),
            None,
            &policy,
        )
        .unwrap()
    else {
        panic!("the benchmark reflected analytic carrier must overlap the selected circle");
    };
    assert!(unexpected_contacts.is_empty(), "unexpected contacts");
    let [left_overlap] = left_overlaps.as_slice() else {
        panic!("the reflected analytic carrier must retain one selected cell");
    };
    let Classification::Decided(two_parallel_end) = left_overlap
        .cusp_parameter_for_other(&region_parameter(algebraic_cut.unit_complement()), &policy)
        .unwrap()
    else {
        panic!("the reflected analytic cut must remain mapped");
    };

    // t^2=1/2 on the rational quarter maps exactly to
    // (1/3, 2*sqrt(2)/3). The minor-arc bulge is 3-2*sqrt(2).
    let sqrt_two = 2.0_f64.sqrt();
    let mut cavalier = Polyline::new_closed();
    cavalier.add(1.0 / 3.0, 2.0 * sqrt_two / 3.0, 3.0 - 2.0 * sqrt_two);
    cavalier.add(-1.0 / 3.0, 2.0 * sqrt_two / 3.0, 0.0);

    let mode = std::env::var("HYPERCURVE_RATIONAL_MAPPED_CAP_BENCH_MODE")
        .unwrap_or_else(|_| "exact_offset".into());
    let iterations = std::env::var("HYPERCURVE_RATIONAL_MAPPED_CAP_BENCH_ITERS")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(32);
    let warmups = std::env::var("HYPERCURVE_RATIONAL_MAPPED_CAP_BENCH_WARMUP")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(1);
    let distance = r!(1 / 8);
    let cap_from_arc = |arc: BezierAlgebraicCuspSemicircleFragment2| -> Option<CurveRegion2> {
        let Classification::Decided(Some(chord_end)) =
            arc.endpoint_point_evidence(true, &policy).ok()?
        else {
            return None;
        };
        let Classification::Decided(Some(chord_start)) =
            arc.endpoint_point_evidence(false, &policy).ok()?
        else {
            return None;
        };
        let Classification::Decided(chord) =
            BezierAlgebraicChord2::try_new(chord_start, chord_end, &policy).ok()?
        else {
            return None;
        };
        let boundary = CurveRegionBoundaryLoop2::new(
            vec![
                BezierSplitFragment2::AlgebraicCuspSemicircle(arc),
                BezierSplitFragment2::AlgebraicChord(chord),
            ],
            &policy,
        )
        .ok()?;
        CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .ok()
    };
    let parallel_cap = || cap_from_arc(parallel_arc.clone());
    let two_parallel_cap = || -> Option<CurveRegion2> {
        let Classification::Decided(arc) = BezierAlgebraicCuspSemicircleFragment2::try_new(
            semicircle.clone(),
            parallel_start.clone(),
            two_parallel_end.clone(),
            false,
            &policy,
        )
        .ok()?
        else {
            return None;
        };
        cap_from_arc(arc)
    };
    let prebuilt_parallel_cap = parallel_cap();
    let prebuilt_two_parallel_cap = two_parallel_cap();
    let offset_cap = |cap: &CurveRegion2| {
        cap.offset_with_policy(distance.clone(), &crate::OffsetCornerStyle2::Bevel, &policy)
            .ok()
            .map(fragment_count)
    };
    let operation = || match mode.as_str() {
        "exact_offset" => cap
            .offset_with_policy(distance.clone(), &crate::OffsetCornerStyle2::Bevel, &policy)
            .map_or(0, fragment_count),
        "parallel_construct" => parallel_cap().map_or(0, |cap| cap.boundary_loops().len()),
        "parallel_exact_offset" => parallel_cap().as_ref().and_then(offset_cap).unwrap_or(0),
        "parallel_prebuilt_exact_offset" => prebuilt_parallel_cap
            .as_ref()
            .and_then(offset_cap)
            .unwrap_or(0),
        "two_parallel_construct" => two_parallel_cap().map_or(0, |cap| cap.boundary_loops().len()),
        "two_parallel_exact_offset" => two_parallel_cap()
            .as_ref()
            .and_then(offset_cap)
            .unwrap_or(0),
        "two_parallel_prebuilt_exact_offset" => prebuilt_two_parallel_cap
            .as_ref()
            .and_then(offset_cap)
            .unwrap_or(0),
        "disabled" => cap.boundary_loops().len(),
        "parallel_disabled" => {
            black_box(&parallel_arc);
            1
        }
        "parallel_prebuilt_disabled" => prebuilt_control(&prebuilt_parallel_cap),
        "two_parallel_disabled" => {
            black_box((&parallel_start, &two_parallel_end));
            1
        }
        "two_parallel_prebuilt_disabled" => prebuilt_control(&prebuilt_two_parallel_cap),
        "cavalier_f64_offset" => cavalier
            .parallel_offset(black_box(-0.125))
            .iter()
            .map(PlineSource::vertex_count)
            .sum(),
        _ => panic!("unknown HYPERCURVE_RATIONAL_MAPPED_CAP_BENCH_MODE={mode:?}"),
    };
    report(
        "nonendpoint_rational_mapped_cap",
        &mode,
        warmups,
        iterations,
        operation,
    );
}

/// Time construction or bevel offset of a lens selected by two circle contacts.
pub(super) fn pair_mapped_lens() {
    let policy = CurveContext::STRICT;
    let lens = || -> Option<CurveRegion2> {
        let first_upper = synthetic_reducible_cusp_semicircle((3, 4), ((2, 3), (4, 5)), &policy);
        let second_upper = synthetic_reducible_cusp_semicircle((1, 4), ((1, 5), (1, 3)), &policy)
            .transform_similarity(
                &Similarity2::try_from_real_affine(
                    Real::one(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    Real::from(6_i8),
                    Real::zero(),
                )
                .ok()?,
            )
            .ok()?;
        let first_lower = first_upper.complementary_half();
        let second_lower = second_upper.complementary_half();
        let (
            BezierAlgebraicCuspSemicirclePairIntersections2::Contacts {
                contacts: top_contacts,
                parameter_map: top_map,
            },
            BezierAlgebraicCuspSemicirclePairIntersections2::Contacts {
                contacts: bottom_contacts,
                parameter_map: bottom_map,
            },
        ) = (
            fixture_value(
                first_upper
                    .pair_intersections(&second_upper, &policy)
                    .ok()?,
            )?,
            fixture_value(
                first_lower
                    .pair_intersections(&second_lower, &policy)
                    .ok()?,
            )?,
        )
        else {
            return None;
        };
        let [top_contact] = top_contacts.as_slice() else {
            return None;
        };
        let [bottom_contact] = bottom_contacts.as_slice() else {
            return None;
        };
        let top_first = top_map.first_contact_parameter(top_contact);
        let top_second = top_map.second_contact_parameter(top_contact);
        let bottom_first = bottom_map.first_contact_parameter(bottom_contact);
        let bottom_second = bottom_map.second_contact_parameter(bottom_contact);
        let fragment = |semicircle, start, end| {
            fixture_value(
                BezierAlgebraicCuspSemicircleFragment2::try_new(
                    semicircle, start, end, false, &policy,
                )
                .ok()?,
            )
        };
        let fragments = vec![
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment(
                first_lower,
                bottom_first,
                BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()),
            )?),
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment(
                first_upper,
                BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()),
                top_first,
            )?),
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment(
                second_upper,
                top_second,
                BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()),
            )?),
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment(
                second_lower,
                BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()),
                bottom_second,
            )?),
        ];
        let boundary = CurveRegionBoundaryLoop2::new(fragments, &policy).ok()?;
        CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .ok()
    };
    let prebuilt = lens();
    let distance = r!(1 / 8);
    let offset = |region: &CurveRegion2| {
        region
            .offset_with_policy(distance.clone(), &crate::OffsetCornerStyle2::Bevel, &policy)
            .ok()
            .map(fragment_count)
    };

    let sqrt_three = 3.0_f64.sqrt();
    let mut cavalier = Polyline::new_closed();
    cavalier.add(0.5, -sqrt_three / 2.0, 1.0 / sqrt_three);
    cavalier.add(0.5, sqrt_three / 2.0, 1.0 / sqrt_three);

    let mode = std::env::var("HYPERCURVE_PAIR_MAPPED_LENS_BENCH_MODE")
        .unwrap_or_else(|_| "exact_offset".into());
    let iterations = std::env::var("HYPERCURVE_PAIR_MAPPED_LENS_BENCH_ITERS")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(32);
    let warmups = std::env::var("HYPERCURVE_PAIR_MAPPED_LENS_BENCH_WARMUP")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(1);
    let operation = || match mode.as_str() {
        "construct" => lens().map_or(0, |region| region.boundary_loops().len()),
        "exact_offset" => lens().as_ref().and_then(offset).unwrap_or(0),
        "prebuilt_exact_offset" => prebuilt
            .as_ref()
            .and_then(|region| offset(black_box(region)))
            .unwrap_or(0),
        "prebuilt_disabled" => prebuilt_control(&prebuilt),
        "construct_disabled" | "disabled" => 1,
        "cavalier_f64_offset" => cavalier
            .parallel_offset(black_box(-0.125))
            .iter()
            .map(PlineSource::vertex_count)
            .sum(),
        _ => panic!("unknown HYPERCURVE_PAIR_MAPPED_LENS_BENCH_MODE={mode:?}"),
    };
    report(
        "pair_mapped_lens_offset",
        &mode,
        warmups,
        iterations,
        operation,
    );
}

/// Compare direct chord caps with caps transported through a coincident circle.
pub(super) fn nested_chord_mapped_cap() {
    let policy = CurveContext::STRICT;
    let cap = |mapped: bool| -> Option<CurveRegion2> {
        let source = synthetic_reducible_cusp_semicircle((3, 4), ((2, 3), (4, 5)), &policy);
        let target = synthetic_reducible_cusp_semicircle((1, 4), ((1, 5), (1, 3)), &policy)
            .transform_similarity(
                &Similarity2::try_from_real_affine(
                    (Real::from(4_i8) / Real::from(5_i8)).ok()?,
                    (-Real::from(3_i8) / Real::from(5_i8)).ok()?,
                    (Real::from(3_i8) / Real::from(5_i8)).ok()?,
                    (Real::from(4_i8) / Real::from(5_i8)).ok()?,
                    Real::from(4_i8),
                    Real::from(3_i8),
                )
                .ok()?,
            )
            .ok()?;
        let BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(overlap) =
            fixture_value(source.pair_intersections(&target, &policy).ok()?)?
        else {
            return None;
        };

        let fifth = (Real::one() / Real::from(5_i8)).ok()?;
        let BezierParameter2::Algebraic(start_parameter) = algebraic_parameter(vec![
            -(Real::one() / Real::from(2_i8)).ok()?,
            Real::zero(),
            Real::one(),
        ]) else {
            return None;
        };
        let BezierParameter2::Algebraic(end_parameter) = algebraic_parameter(vec![
            -(Real::one() / Real::from(3_i8)).ok()?,
            Real::zero(),
            Real::one(),
        ]) else {
            return None;
        };
        let endpoint = |start_x: i8,
                        end_x: i8,
                        parameter: &BezierAlgebraicParameter2|
         -> Option<CurvePoint2> {
            let curve = RationalBezier2::try_from_subcurve(&BezierSubcurve2::Quadratic(
                QuadraticBezier2::from_line_segment(
                    LineSeg2::try_new(
                        Point2::new(Real::from(start_x), Real::from(4_i8) * &fifth),
                        Point2::new(Real::from(end_x), Real::from(4_i8) * &fifth),
                    )
                    .ok()?,
                ),
            ))
            .ok()?;
            Some(CurvePoint2::from(fixture_value(
                curve
                    .point_at_algebraic_parameter(parameter, &policy)
                    .ok()?,
            )?))
        };
        let secant = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            endpoint(-2, -1, &start_parameter)?,
            endpoint(1, 2, &end_parameter)?,
            BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        );
        let BezierAlgebraicCuspSemicircleChordIntersections2::Contacts {
            contacts,
            parameter_map,
        } = fixture_value(
            source
                .axis_chord_intersections_in_domain(&secant, true, &policy)
                .ok()?,
        )?
        else {
            return None;
        };
        let [left_contact, right_contact] = contacts.as_slice() else {
            return None;
        };
        let (left_source_parameter, left_point) = parameter_map.contact_evidence(left_contact);
        let (right_source_parameter, right_point) = parameter_map.contact_evidence(right_contact);
        let left_chord_parameter = fixture_value(
            secant
                .parameter_at_certified_point(left_point, &policy)
                .ok()?,
        )??;
        let right_chord_parameter = fixture_value(
            secant
                .parameter_at_certified_point(right_point, &policy)
                .ok()?,
        )??;
        let closing_chord = BezierAlgebraicChord2::from_ordered_parameter_range(
            &secant,
            &left_chord_parameter,
            &right_chord_parameter,
            &policy,
        )
        .ok()?;
        let (semicircle, right_parameter, left_parameter) = if mapped {
            (
                target,
                overlap.map_parameter(&right_source_parameter, true),
                overlap.map_parameter(&left_source_parameter, true),
            )
        } else {
            (source, right_source_parameter, left_source_parameter)
        };
        let arc = fixture_value(
            BezierAlgebraicCuspSemicircleFragment2::try_new(
                semicircle,
                right_parameter,
                left_parameter,
                false,
                &policy,
            )
            .ok()?,
        )?;
        let boundary = CurveRegionBoundaryLoop2::new(
            vec![
                BezierSplitFragment2::AlgebraicCuspSemicircle(arc),
                BezierSplitFragment2::AlgebraicChord(closing_chord),
            ],
            &policy,
        )
        .ok()?;
        CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .ok()
    };
    let prebuilt_mapped = cap(true);
    let prebuilt_direct = cap(false);
    let distance = r!(1 / 8);
    let offset = |region: &CurveRegion2| {
        region
            .offset_with_policy(distance.clone(), &crate::OffsetCornerStyle2::Bevel, &policy)
            .ok()
            .map(fragment_count)
    };

    let mut cavalier = Polyline::new_closed();
    cavalier.add(0.6, 0.8, 1.0 / 3.0);
    cavalier.add(-0.6, 0.8, 0.0);

    let mode = std::env::var("HYPERCURVE_NESTED_CHORD_CAP_BENCH_MODE")
        .unwrap_or_else(|_| "mapped_exact_offset".into());
    let iterations = std::env::var("HYPERCURVE_NESTED_CHORD_CAP_BENCH_ITERS")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(32);
    let warmups = std::env::var("HYPERCURVE_NESTED_CHORD_CAP_BENCH_WARMUP")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(1);
    let operation = || match mode.as_str() {
        "mapped_construct" => cap(true).map_or(0, |region| region.boundary_loops().len()),
        "mapped_exact_offset" => cap(true).as_ref().and_then(offset).unwrap_or(0),
        "mapped_prebuilt_exact_offset" => prebuilt_mapped
            .as_ref()
            .and_then(|region| offset(black_box(region)))
            .unwrap_or(0),
        "direct_construct" => cap(false).map_or(0, |region| region.boundary_loops().len()),
        "direct_exact_offset" => cap(false).as_ref().and_then(offset).unwrap_or(0),
        "direct_prebuilt_exact_offset" => prebuilt_direct
            .as_ref()
            .and_then(|region| offset(black_box(region)))
            .unwrap_or(0),
        "mapped_prebuilt_disabled" => prebuilt_control(&prebuilt_mapped),
        "direct_prebuilt_disabled" => prebuilt_control(&prebuilt_direct),
        "mapped_disabled" | "direct_disabled" => 1,
        "cavalier_f64_offset" => cavalier
            .parallel_offset(black_box(-0.125))
            .iter()
            .map(PlineSource::vertex_count)
            .sum(),
        _ => panic!("unknown HYPERCURVE_NESTED_CHORD_CAP_BENCH_MODE={mode:?}"),
    };
    report(
        "nested_chord_mapped_cap",
        &mode,
        warmups,
        iterations,
        operation,
    );
}

/// Measure oblique cap construction, the first bevel offset or its retained re-offset.
pub(super) fn independent_oblique_chord_cap() {
    let policy = CurveContext::STRICT;
    let cap = || -> Option<CurveRegion2> {
        let circle = synthetic_reducible_cusp_semicircle((3, 4), ((2, 3), (4, 5)), &policy);
        let selected_parameter = |denominator: i8| {
            let BezierParameter2::Algebraic(parameter) = algebraic_parameter(vec![
                -(Real::one() / Real::from(denominator)).ok()?,
                Real::zero(),
                Real::one(),
            ]) else {
                return None;
            };
            Some(parameter)
        };
        let endpoint_on_support =
            |x0: i8, parameter: &BezierAlgebraicParameter2| -> Option<CurvePoint2> {
                let x0 = Real::from(x0);
                let x1 = &x0 + Real::one();
                let y = |x: &Real| -> Option<Real> {
                    (((Real::from(7_i8) / Real::from(2_i8)).ok()? - Real::from(3_i8) * x)
                        / Real::from(4_i8))
                    .ok()
                };
                let curve = RationalBezier2::try_from_subcurve(&BezierSubcurve2::Quadratic(
                    QuadraticBezier2::from_line_segment(
                        LineSeg2::try_new(
                            Point2::new(x0.clone(), y(&x0)?),
                            Point2::new(x1.clone(), y(&x1)?),
                        )
                        .ok()?,
                    ),
                ))
                .ok()?;
                Some(CurvePoint2::from(fixture_value(
                    curve
                        .point_at_algebraic_parameter(parameter, &policy)
                        .ok()?,
                )?))
            };
        let secant = fixture_value(
            BezierAlgebraicChord2::try_new(
                endpoint_on_support(-3, &selected_parameter(5)?)?,
                endpoint_on_support(2, &selected_parameter(7)?)?,
                &policy,
            )
            .ok()?,
        )?;
        let contacts = fixture_value(circle.chord_intersections(&secant, &policy).ok()?)?;
        let [left, right] = contacts.as_slice() else {
            return None;
        };
        let arc = fixture_value(
            BezierAlgebraicCuspSemicircleFragment2::try_new(
                circle,
                right.cusp_parameter.clone(),
                left.cusp_parameter.clone(),
                false,
                &policy,
            )
            .ok()?,
        )?;
        let closing_chord = BezierAlgebraicChord2::from_ordered_parameter_range(
            &secant,
            &left.chord_parameter,
            &right.chord_parameter,
            &policy,
        )
        .ok()?;
        let boundary = CurveRegionBoundaryLoop2::new(
            vec![
                BezierSplitFragment2::AlgebraicCuspSemicircle(arc),
                BezierSplitFragment2::AlgebraicChord(closing_chord),
            ],
            &policy,
        )
        .ok()?;
        CurveRegion2::try_new_with_loop_topology(
            vec![boundary],
            vec![CurveRegionLoopRole::Material],
            vec![FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left],
        )
        .ok()
    };
    let first_distance = r!(1 / 8);
    let second_distance = r!(1 / 16);
    let first_offset = |region: &CurveRegion2| {
        region
            .offset_with_policy(
                first_distance.clone(),
                &crate::OffsetCornerStyle2::Bevel,
                &policy,
            )
            .ok()
            .map(certified)
    };
    let second_offset = |region: &CurveRegion2| {
        region
            .offset_with_policy(
                second_distance.clone(),
                &crate::OffsetCornerStyle2::Bevel,
                &policy,
            )
            .ok()
            .map(fragment_count)
    };
    let prebuilt_cap = cap();
    let prebuilt_first_offset = prebuilt_cap.as_ref().and_then(first_offset);

    let root_51 = 51.0_f64.sqrt();
    let mut cavalier = Polyline::new_closed();
    cavalier.add(
        0.42 + 2.0 * root_51 / 25.0,
        0.56 - 3.0 * root_51 / 50.0,
        (3.0_f64 / 17.0).sqrt(),
    );
    cavalier.add(
        0.42 - 2.0 * root_51 / 25.0,
        0.56 + 3.0 * root_51 / 50.0,
        0.0,
    );

    let mode = std::env::var("HYPERCURVE_OBLIQUE_CHORD_CAP_BENCH_MODE")
        .unwrap_or_else(|_| "prebuilt_reoffset".into());
    let iterations = std::env::var("HYPERCURVE_OBLIQUE_CHORD_CAP_BENCH_ITERS")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(8);
    let warmups = std::env::var("HYPERCURVE_OBLIQUE_CHORD_CAP_BENCH_WARMUP")
        .ok()
        .map(|value| value.parse::<u64>().unwrap())
        .unwrap_or(1);
    let operation = || match mode.as_str() {
        "construct" => cap().map_or(0, |region| region.boundary_loops().len()),
        "exact_offset" => cap()
            .as_ref()
            .and_then(first_offset)
            .map_or(0, |region| region.boundary_loops().len()),
        "prebuilt_exact_offset" => prebuilt_cap
            .as_ref()
            .and_then(|region| first_offset(black_box(region)))
            .map_or(0, |region| region.boundary_loops().len()),
        "reoffset" => cap()
            .as_ref()
            .and_then(first_offset)
            .as_ref()
            .and_then(second_offset)
            .unwrap_or(0),
        "prebuilt_reoffset" => prebuilt_first_offset
            .as_ref()
            .and_then(|region| second_offset(black_box(region)))
            .unwrap_or(0),
        "construct_disabled" | "disabled" => 1,
        "prebuilt_disabled" => prebuilt_control(&prebuilt_cap),
        "prebuilt_reoffset_disabled" => prebuilt_control(&prebuilt_first_offset),
        "cavalier_f64_offset" => cavalier
            .parallel_offset(black_box(-0.125))
            .iter()
            .map(PlineSource::vertex_count)
            .sum(),
        "cavalier_f64_reoffset" => cavalier
            .parallel_offset(black_box(-0.125))
            .iter()
            .flat_map(|polyline| polyline.parallel_offset(black_box(-0.0625)))
            .map(|polyline| polyline.vertex_count())
            .sum(),
        _ => panic!("unknown HYPERCURVE_OBLIQUE_CHORD_CAP_BENCH_MODE={mode:?}"),
    };
    report(
        "independent_oblique_chord_cap",
        &mode,
        warmups,
        iterations,
        operation,
    );
}
