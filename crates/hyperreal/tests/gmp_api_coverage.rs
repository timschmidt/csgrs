//! Classify public numeric API names and exercise the reference formulas used in timed rows.
//!
//! The catalog scans declarations in the rational, Real and Computable sources and looks
//! for matching names or listed exceptions. It merges equal names across types.
//! A textual occurrence can satisfy the check without a timed call. Numerical tests check selected
//! GMP rational results and compare rounded MPFR points with native certified enclosures.

/// Reference implementations used by the timed rows.
#[path = "../benches/support/gmp_reference.rs"]
mod gmp_reference;
/// Release each oracle worker's local MPFR caches on exit.
#[path = "support/mpfr.rs"]
mod mpfr;

use gmp_reference::*;
use hyperreal::{Rational, Real};
use rug::{Float, Integer, Rational as GmpRational};
use std::{collections::BTreeSet, fs, path::Path};

/// Public names with representation-specific contracts.
const SEPARATELY_CLASSIFIED_NAMES: &[&str] = &[
    // Cancellation and formatting-framework hooks.
    "abort",
    "abort_signal",
    // Atomic cancellation observation, independent of numeric evaluation.
    "is_aborted",
    // Native reciprocal admission distinguishes an unresolved zero condition,
    // proved zero and cancellation. GMP rational division has no such proof floor.
    "inverse_until",
    "approx_signal",
    "approximate",
    "decimal",
    // Borrowed Display view over the existing fixed-decimal formatter; no
    // separate numeric operation. Cancellation/tiny/ordinary presentation
    // costs are retained in the native point-consumer evidence campaign.
    "fixed_decimal",
    // Certified enclosure formatting with explicit unknown-zero/refinement
    // failure has no like-for-like MPFR operation. Exact-rational and MPFR
    // output checks live in tests/checked_scientific.rs.
    "try_scientific",
    // Checked adaptive rounding and its diagnostic view share the same
    // certification boundary; see tests/checked_decimal.rs.
    "try_decimal",
    "diagnostic_decimal",
    // Rational storage and display-policy introspection.
    "one_ref",
    "prefer_fraction",
    "storage_class",
    "storage_identity",
    // Borrowed, potentially unreduced storage for resource admission. GMP's
    // component references do not model Hyperreal's lazy reduction/cache
    // contract; arithmetic/tests.rs checks raw parts before and after warming.
    "ratio_parts",
    // Admission charges the largest stored operand of a pending reduction,
    // even when its result is cached. GMP has no corresponding work receipt.
    // tests/reduction_input_bits.rs covers reduced, deferred and warm storage.
    "reduction_input_bits",
    // Magnitude probes expose internal algorithm crossover workloads, which
    // this catalogue classifies separately from the rational numeric API.
    "gcd_magnitudes",
    "gcd_magnitudes_half_gcd_candidate",
    "gcd_magnitudes_lehmer_baseline",
    "multiply_magnitudes_toom4_candidate",
    "multiply_magnitudes_toom6_candidate",
    "multiply_magnitudes_toom8_candidate",
    "multiply_magnitudes_ntt_candidate",
    "multiply_magnitudes_selected",
    "div_rem_magnitudes_backend_batch",
    "div_rem_magnitudes_barrett_batch_candidate",
    "div_rem_magnitudes_barrett_candidate",
    // Structural facts, retained exact values, and exact-set schedules.
    "affine_plane3_coefficients_known_dyadic",
    "checked_exact_integer_cross_difference_quotient",
    "checked_exact_integer_scaled_difference",
    "checked_exact_integer_quotient",
    "clear_common_denominator_slice",
    "dyadic_difference_numerator_magnitude",
    "definitely_irrational",
    "definitely_not_equal",
    "definitely_one",
    "definitely_zero",
    "detailed_facts",
    "exact_rational",
    "exact_quadratic_normal_form",
    "exact_rational_normal_form",
    "extended_rational_normal_form",
    "exact_rational_affine_det2_word_sign",
    "exact_rational_affine_det3_word_sign",
    "certified_rational_linear_form4_sign",
    "exact_rational_complex_product_known_exact",
    "exact_rational_complex_quotient_known_exact",
    "exact_rational_det3_word_sign",
    "exact_rational_matrix3_inverse_known_exact",
    "exact_rational_matrix3_inverse_known_dyadic",
    "exact_rational_matrix4_inverse_known_exact",
    "exact_rational_matrix4_inverse_known_dyadic",
    "exact_rational_normalize_known_exact",
    "exact_rational_ref",
    "exact_rational_reuse_evidence",
    "exact_rational_sparse_homogeneous_plane_intersection3",
    "exact_rational_signed_product_sum",
    "exact_rational_signed_product_sum2_known_exact",
    "exact_rational_signed_product_sum_known_exact",
    "exact_rational_signed_product_sum_known_dyadic",
    "exact_rational_signed_product_sum_known_shared_denominator",
    "exact_set_facts",
    "from_f64",
    "from_affine_point3",
    "from_rationals",
    "from_reals",
    "has_dyadic_schedule",
    "has_integer_grid_schedule",
    "has_shared_denominator_schedule",
    "has_signed_unit_schedule",
    // A partial, retained-structure equality proof: None is inconclusive even
    // for some exact rational pairs. GMP's total rational equality and MPFR's
    // rounded-value comparison do not expose this proof-search boundary.
    // The nine-family Point2 consumer probe retains its costs and fallback.
    "immediate_equality",
    "immediate_sign",
    "is_exact_dyadic_rational",
    "is_nonempty_exact_rational",
    "is_rational",
    "is_structural_negation_of",
    // Equality of retained symbolic bases plus proportional rational scales.
    // GMP rationals and rounded MPFR points carry no opaque basis identity.
    "structural_scale_sign",
    "numerator_magnitude_gcd",
    "primitive_bigint_ratio",
    "primitive_integer_ratio",
    // Stored expression-graph and rational size; a growth diagnostic.
    "representation_size",
    "shared_denominator_kind",
    "sign_pattern",
    // Both input forms use the same exact dynamic kernel. Its native and
    // wide schedules have separate arithmetic and ring consumer tests.
    "signed_product_sum2_ordering_iter",
    "signed_product_sum2_ordering_slice",
    "signed_product_sum_known_dyadic",
    "structural_facts",
    "zero_one_or_minus_one",
    "zero_or_one",
    // Total multivalued floor-or-ceiling choice; MPFR exposes directional or
    // nearest rounding, not this constructive relation.
    "near_integer",
    // Exact selected radical-field certificates and branch reconstruction;
    // GMP/MPFR has no matching algebraic identity or selected-root proof API.
    "compact_pi_laurent",
    "compact_quadratic_tower",
    "quadratic_tower_annihilating_polynomial",
    "quadratic_tower_positive_rational_branch",
    "quadratic_tower_sign",
    "radical_tower_sign",
    "sign_polynomial_at_rational_square_root",
    // Certified domain/evidence queries. MPFR reports a value or NaN but does
    // not expose Hyperreal's proof state, precision schedule, or refinement API.
    "acosh_domain",
    "asin_acos_domain",
    "atanh_domain",
    "certified_cmp_until",
    "certified_dyadic_interval",
    "certified_rational_interval",
    "cached_rational_interval",
    "certified_eq_until",
    "certified_sign_until",
    "domain_facts",
    "inverse_ref_assuming_nonzero",
    "log_domain",
    "reciprocal_domain",
    "refine_sign_until",
    "sqrt_domain",
    "try_atan2",
    "try_atan2_until",
    "try_compare_to_until",
    // Certified predicates and retained exact/filtered geometry queries.
    "certified_affine_det2_sign",
    "certified_affine_det2_sign_exact_dyadic_f64",
    "certified_affine_det3_sign",
    "certified_enclosure",
    "certified_incircle2_sign",
    "certified_insphere3_sign",
    "certified_linear_form3_sign",
    "certified_rational_line2_sign",
    "compare_first_parameter",
    "compare_first_parameter_normalized",
    "compare_first_parameter_to_compact",
    "compare_second_parameter",
    "compare_second_parameter_normalized",
    "compare_second_parameter_to_compact",
    // Checked i128 line filters can decline on intermediate overflow.
    // GMP integer signs have no corresponding refusal. The direction
    // regression below checks both the signs and this distinction.
    "direction_cross_sign",
    "direction_cross_dot_sign",
    "direction_linear_form_sign",
    // Exact normalization retains a shared radical and can fail on
    // domain or refinement. A GMP rational pair cannot express that
    // general result. Check rational output and zero rejection below.
    "normalize2",
    "exact_rational_dominant_affine_cross_axis",
    "exact_rational_line_intersection2_point_known_dyadic",
    "exact_rational_line_intersection2_point_known_dyadic_wide",
    "first_signs",
    "from_certified_enclosures",
    "materialize_first_parameter",
    "materialize",
    "materialize_second_parameter",
    "normalized_coefficients",
    "intersection_point",
    "intersection_point_f64",
    "from_point3",
    "second_signs",
    "segment_intersection_coordinate_enclosure",
    "sign_query",
    "sign_reals",
    "signs_exact_dyadic_f64",
    "sign_point3",
    "sign_point3_pair",
    "sign_rationals",
    "retained_intersection_point_f64",
    "wide_intersection_point",
    "wide_intersection_point_f64",
    "wide_retained_intersection_point_f64",
];

/// Visit Rust files under the supplied source directory, including test modules.
/// This fixture assumes readable UTF-8 source files and an acyclic directory tree.
fn collect_rust_files(directory: &Path, files: &mut Vec<std::path::PathBuf>) {
    for entry in fs::read_dir(directory).expect("source directory must be readable") {
        let path = entry.expect("source entry must be readable").path();
        if path.is_dir() {
            collect_rust_files(&path, files);
        } else if path.extension().is_some_and(|extension| extension == "rs") {
            files.push(path);
        }
    }
}

/// Find literal `pub fn ` or `pub const fn ` text on a line and take the name
/// before a generic list or parameter list. Comments and strings are scanned too.
/// Macro expansions and declarations with other qualifier or line layouts can be missed.
fn public_function_names(source: &str) -> impl Iterator<Item = &str> {
    source.lines().filter_map(|line| {
        let declaration = line
            .split_once("pub const fn ")
            .map(|(_, declaration)| declaration)
            .or_else(|| {
                line.split_once("pub fn ")
                    .map(|(_, declaration)| declaration)
            })?;
        declaration
            .split(['(', '<'])
            .next()
            .map(str::trim)
            .filter(|name| !name.is_empty())
    })
}

/// Match a name between ASCII identifier boundaries in the benchmark source.
fn contains_word(source: &str, word: &str) -> bool {
    source.match_indices(word).any(|(start, _)| {
        let before = source[..start].chars().next_back();
        let after = source[start + word.len()..].chars().next();
        !before.is_some_and(|character| character.is_ascii_alphanumeric() || character == '_')
            && !after.is_some_and(|character| character.is_ascii_alphanumeric() || character == '_')
    })
}

/// Require each scanned name to occur in the benchmark text or the exception list.
/// Reject exceptions whose name is absent from the scanned sources.
#[test]
fn every_public_numeric_api_is_benchmarked_or_explicitly_classified() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let benchmark = fs::read_to_string(root.join("benches/gmp_api.rs"))
        .expect("GMP benchmark source must exist");
    let excluded: BTreeSet<_> = SEPARATELY_CLASSIFIED_NAMES.iter().copied().collect();

    let mut source_files = Vec::new();
    for directory in ["src/rational", "src/real", "src/computable"] {
        collect_rust_files(&root.join(directory), &mut source_files);
    }

    let mut public = BTreeSet::new();
    for path in source_files {
        let source = fs::read_to_string(path).expect("Rust source must be readable");
        public.extend(public_function_names(&source).map(str::to_owned));
    }

    let unclassified: Vec<_> = public
        .iter()
        .filter(|name| !excluded.contains(name.as_str()) && !contains_word(&benchmark, name))
        .cloned()
        .collect();
    assert!(
        unclassified.is_empty(),
        "public numeric APIs missing a GMP benchmark or explicit classification: {unclassified:?}"
    );

    let stale_exclusions: Vec<_> = excluded
        .iter()
        .filter(|name| !public.contains(**name))
        .copied()
        .collect();
    assert!(
        stale_exclusions.is_empty(),
        "stale GMP benchmark classifications: {stale_exclusions:?}"
    );
}

/// Use the 3-4-5 triangle to check exact normalization and compare all
/// three direction queries with unbounded integer formulas. The word
/// filters can decline even a zero determinant if its products overflow.
#[test]
fn direction_filters_and_normalization_have_distinct_domains() {
    use hyperreal::{AffineDet2ExactWordFilter, Problem, RealSign};

    let zero = Real::zero();
    let (x, y) = (Real::from(3), Real::from(4));
    let direction =
        |x: &Real, y: &Real| AffineDet2ExactWordFilter::from_reals([&zero, &zero], [x, y]).unwrap();
    let a = direction(&x, &y);
    let b = direction(&zero, &Real::from(5));
    let (bx, by) = (Integer::from(0), Integer::from(5));
    let cross: Integer = by.clone() * 3 - bx.clone() * 4;
    let dot: Integer = bx * 3 + by * 4;
    let sign = |value: Integer| match value.cmp(&Integer::from(0)) {
        std::cmp::Ordering::Less => RealSign::Negative,
        std::cmp::Ordering::Equal => RealSign::Zero,
        std::cmp::Ordering::Greater => RealSign::Positive,
    };
    assert_eq!(a.direction_cross_sign(&b), Some(sign(cross.clone())));
    for (p, q) in [(4, -3), (-4, 3), (1, 2), (-1, -2)] {
        let weights = [&Real::from(p), &Real::from(q)];
        assert_eq!(
            a.direction_cross_dot_sign(&b, weights),
            Some(sign(cross.clone() * p + dot.clone() * q))
        );
        assert_eq!(
            a.direction_linear_form_sign(weights),
            Some(sign(Integer::from(3) * p + Integer::from(4) * q))
        );
    }
    let large = Real::integer((1_i128 << 80).into());
    let diagonal = direction(&large, &large);
    assert_eq!(diagonal.direction_cross_sign(&diagonal), None);
    assert_eq!(a.direction_linear_form_sign([&Real::pi(), &zero]), None);
    let (u, v) = Real::normalize2(&x, &y).unwrap();
    assert_eq!(u, Real::new(Rational::fraction(3, 5).unwrap()));
    assert_eq!(v, Real::new(Rational::fraction(4, 5).unwrap()));
    assert_eq!(Real::normalize2(&zero, &zero), Err(Problem::DivideByZero));
}

/// Check the signed primitive row against explicit integer coordinates
/// while reusing both output vectors across changes of length and content.
/// Multiplying the first row by 70 gives [−12, 0, 45, −21] with GCD three.
#[test]
fn primitive_ratio_replaces_the_previous_row_without_reversing_signs() {
    let mut native = Vec::new();
    let mut reference = Vec::new();
    for (row, expected) in [
        (
            &[(-6_i64, 35_u64), (0, 1), (9, 14), (-3, 10)][..],
            &[-4, 0, 15, -7][..],
        ),
        (&[(0, 1), (-5, 9)], &[0, -1]),
        (&[(0, 1), (0, 1), (0, 1)], &[0, 0, 0]),
        (&[], &[]),
    ] {
        let values = row
            .iter()
            .map(|&(n, d)| Rational::fraction(n, d).unwrap())
            .collect::<Vec<_>>();
        let refs = values.iter().collect::<Vec<_>>();
        let gmp = row
            .iter()
            .copied()
            .map(GmpRational::from)
            .collect::<Vec<_>>();
        Rational::write_primitive_bigint_ratio(&refs, &mut native).unwrap();
        gmp_write_primitive_ratio(&gmp, &mut reference);
        assert_eq!(
            native,
            expected
                .iter()
                .copied()
                .map(num::BigInt::from)
                .collect::<Vec<_>>()
        );
        assert_eq!(
            reference,
            expected
                .iter()
                .copied()
                .map(Integer::from)
                .collect::<Vec<_>>()
        );
    }
}

/// Compare the rounded MPFR point with a certified enclosure of the native difference.
/// The absolute margin covers working-precision rounding on these small fixtures.
fn check_point(
    input: f64,
    reference: fn(Float) -> Float,
    native: fn(Real) -> Result<Real, hyperreal::Problem>,
) {
    mpfr::cleanup_on_thread_exit();
    let point = reference(Float::with_val(GMP_PRECISION, input));
    let rounded: Real = point
        .to_rational()
        .expect("finite reference")
        .to_string()
        .parse()
        .unwrap();
    let [lo, hi] = (native(Real::try_from(input).unwrap()).unwrap() - rounded)
        .certified_rational_interval(-144)
        .unwrap();
    let tolerance = Rational::fraction(1, 2).unwrap().powi(120.into()).unwrap();
    assert!(
        lo >= -tolerance.clone() && hi <= tolerance,
        "input {input}: [{lo}, {hi}]"
    );
}

/// Normalize by pi on both sides of zero and preserve the removable value one.
#[test]
fn normalized_sinc_reference_agrees_at_the_benchmark_input_and_zero() {
    for x in [0.75, -0.75, 0.0, 1.0] {
        check_point(x, gmp_sinc_pi, Real::sinc_pi);
    }
}

/// Cosc is even and tends to one half even when the working precision rounds cos(x) to one.
#[test]
fn cosine_quotient_reference_preserves_the_small_angle_limit() {
    for x in [0.75, -0.75, 0.0, 2.0_f64.powi(-100)] {
        check_point(x, gmp_cosc, Real::cosc);
    }
}

/// At zero the ratio is sqrt(2/pi). Opposite nonzero inputs distinguish its lower tail.
#[test]
fn inverse_mills_reference_uses_density_over_lower_tail_probability() {
    for x in [0.0, -0.75, 0.75] {
        check_point(x, gmp_normal_inverse_mills, Real::normal_inverse_mills);
    }
}

/// Reduced numerator and denominator need a common exponent, odd for a negative base result.
#[test]
fn rational_perfect_power_requires_one_shared_exponent() {
    for (n, d, expected) in [
        (16, 27, false),
        (81, 16, true),
        (-81, 16, false),
        (-8, 27, true),
        (1, 49, true),
        (0, 1, true),
        (-1, 1, true),
    ] {
        assert_eq!(
            gmp_rational_is_perfect_power(&GmpRational::from((n, d))),
            expected,
            "{n}/{d}"
        );
        assert_eq!(
            Rational::fraction(n, d as u64).unwrap().is_perfect_power(),
            expected
        );
    }
}

/// A half-subnormal lies strictly between zero and the least subnormal in either direction.
#[test]
fn rational_enclosure_rounds_outward_at_the_subnormal_boundary() {
    mpfr::cleanup_on_thread_exit();
    let tiny = GmpRational::from((1, Integer::from(1) << 1075_u32));
    let least = f64::from_bits(1);
    assert_eq!(gmp_rational_f64_enclosure(&tiny), Some([0.0, least]));
    assert_eq!(gmp_rational_f64_enclosure(&-tiny), Some([-least, -0.0]));
}

/// Exact conversion and finite enclosure separate representable values, rounded values and overflow.
#[test]
fn rational_binary64_reference_checks_the_represented_value() {
    mpfr::cleanup_on_thread_exit();
    for value in [0.0, -1.25, f64::from_bits(1), f64::MIN_POSITIVE, f64::MAX] {
        let rational = GmpRational::from_f64(value).unwrap();
        assert_eq!(gmp_rational_exact_f64(&rational), Some(value));
        assert_eq!(gmp_rational_f64_enclosure(&rational), Some([value, value]));
    }
    let pi_approximation = GmpRational::from((355, 113));
    assert_eq!(gmp_rational_exact_f64(&pi_approximation), None);
    let [lo, hi] = gmp_rational_f64_enclosure(&pi_approximation).unwrap();
    assert!(lo < pi_approximation && pi_approximation < hi);
    let overflow = GmpRational::from(Integer::from(1) << 1024_u32);
    for value in [overflow.clone(), -overflow] {
        assert_eq!(gmp_rational_exact_f64(&value), None);
        assert_eq!(gmp_rational_f64_enclosure(&value), None);
    }
}

/// Reject rounded and nonfinite MPFR values at the exact binary64 boundary.
#[test]
fn exact_binary64_checks_the_mpfr_point() {
    mpfr::cleanup_on_thread_exit();
    let one = Float::with_val(GMP_PRECISION, 1);
    let above = one.clone() + (one.clone() >> 80_u32);
    assert_eq!(gmp_float_exact_f64(&one), Some(1.0));
    assert_eq!(gmp_float_exact_f64(&above), None);
    for nonfinite in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            gmp_float_exact_f64(&Float::with_val(GMP_PRECISION, nonfinite)),
            None
        );
    }
}

/// Division by zero, including zero over zero, returns the same typed cause as checked_div.
#[test]
fn checked_rational_quotient_guards_the_reference_divisor() {
    let zero = GmpRational::from(0);
    let value = GmpRational::from((3, 5));
    for dividend in [&zero, &value] {
        assert_eq!(
            gmp_checked_div(dividend, &zero),
            Err(hyperreal::Problem::DivideByZero)
        );
    }
    assert_eq!(
        gmp_checked_div(&value, &GmpRational::from(-2)),
        Ok(GmpRational::from((-3, 10)))
    );
}

/// Symmetry gives I_(1/2)(34,34) = 1/2 even though binomial intermediates exceed u64.
#[test]
fn beta_reference_handles_wide_coefficients() {
    mpfr::cleanup_on_thread_exit();
    let half = Float::with_val(GMP_PRECISION, 0.5);
    assert_eq!(
        gmp_regularized_beta_integer(34, 34, half.clone()),
        Some(half)
    );
}

/// Reject invalid shapes, an unrepresentable polynomial degree and arguments outside the CDF domain.
#[test]
fn beta_reference_checks_shapes_and_argument() {
    mpfr::cleanup_on_thread_exit();
    for (a, b, x) in [
        (0, 1, 0.5),
        (1, 0, 0.5),
        (u32::MAX, 2, 0.5),
        (1, 1, -1.0),
        (1, 1, 1.5),
        (1, 1, f64::NAN),
    ] {
        assert!(gmp_regularized_beta_integer(a, b, Float::with_val(GMP_PRECISION, x)).is_none());
    }
    let one = Float::with_val(GMP_PRECISION, 1);
    assert_eq!(
        gmp_regularized_beta_integer(u32::MAX, 1, one.clone()),
        Some(one)
    );
}

/// Compare every prefix with an independently materialized GMP sum. Vary
/// signs, zeros and denominators through a wide LCM, then cancel the same
/// products in reverse order to recover exact equality.
#[test]
fn dynamic_product_ordering_matches_gmp_through_cancellation() {
    let mut sum = GmpRational::from(0);
    let mut terms = Vec::new();
    for (i, undo) in (1_i64..=80)
        .map(|i| (i, false))
        .chain((1..=80).rev().map(|i| (i, true)))
    {
        let x = (i % 11 - 5, (2 * i + 1) as u64);
        let y = (i % 13 - 6, (3 * i + 2) as u64);
        let add = (i % 3 == 0) ^ undo;
        let product = GmpRational::from(x) * GmpRational::from(y);
        if add {
            sum += product;
        } else {
            sum -= product;
        }
        terms.push((
            add,
            Rational::fraction(x.0, x.1).unwrap(),
            Rational::fraction(y.0, y.1).unwrap(),
        ));
        let actual = Rational::signed_product_sum2_ordering_iter(
            terms.iter().map(|(add, x, y)| (*add, [x, y])),
        );
        assert_eq!(actual, sum.cmp0(), "prefix {}", terms.len());
    }
    assert_eq!(sum, 0);
}
