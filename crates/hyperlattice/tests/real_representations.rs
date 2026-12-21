//! A finite scalar-representation corpus exercised through Hyperlattice carriers.
//!
//! The 22 positive recipes name the current private Hyperreal certificate variants
//! and cover its eight public structural kinds. Selected carrier operations and all
//! 484 ordered recipe pairs are exercised, not every value or operation in those
//! families. Tests use both structural assertions and `assert_consistent_real`, whose
//! fallback checks overlapping enclosures when equality and difference sign are both undecided.
//!
//! Feature-gated tests inspect serialized tags, exercise three aggregate
//! Arbitrary byte patterns and replay the scalar representation fuzz callback.
//! They do not establish general exact replay, fresh-process validation,
//! cancellation responsiveness, or exhaustive generator coverage.

use hyperlattice::{
    Complex, HomogeneousPoint3, Matrix3, Matrix4, Point2, Point3, ProjectivePlane3, Rational, Real,
    Vector2, Vector3, Vector4, dot2, intersect_three_planes, squared_distance2, wedge2,
};
use hyperreal::StructuralKind;

#[path = "../../hyperreal/tests/support/representation_checks.rs"]
mod representation_checks;
#[cfg(feature = "arbitrary")]
#[path = "support/representation_fuzz.rs"]
mod representation_fuzz;
#[path = "support/representation_products.rs"]
mod representation_products;
#[path = "../../hyperreal/tests/support/representations.rs"]
mod representations;
#[cfg(feature = "serde")]
#[path = "../../hyperreal/tests/support/serde_variants.rs"]
mod serde_variants;
use representations::optimized_certificate_representatives as representation_cases;

/// Map each of the eight public structural kinds to one slot of the coverage bitmap.
///
/// The exhaustive match forces a source update when a public enum variant is added;
/// it does not enumerate the private certificate payloads.
fn structural_kind_index(kind: StructuralKind) -> usize {
    match kind {
        StructuralKind::ExactRational => 0,
        StructuralKind::PiLike => 1,
        StructuralKind::ExpLike => 2,
        StructuralKind::SqrtLike => 3,
        StructuralKind::LogLike => 4,
        StructuralKind::TrigExact => 5,
        StructuralKind::ProductConstant => 6,
        StructuralKind::ComputableOpaque => 7,
    }
}

/// Check selected invalid-domain facts remain typed errors with either abort-flag state.
///
/// Each recipe is scaled by -10, -1, 1, and 10. Only domains already classified Invalid
/// trigger ln/log10 or asin/acos calls; valid and unknown domains are not tested here.
/// The caller's flag must retain its initial value. Success does not prove that an
/// active flag interrupts a valid, expensive computation.
#[test]
fn native_scalar_domains_keep_invalid_certificates_across_all_representations() {
    use hyperlattice::DomainStatus;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};

    for case in representation_cases() {
        for scale in [-10, -1, 1, 10] {
            let value = &case.value * &Real::from(scale);
            let domains = value.domain_facts();
            for active in [false, true] {
                let signal = Arc::new(AtomicBool::new(active));
                let mut input = value.clone();
                input.abort(signal.clone());
                if domains.log == DomainStatus::Invalid {
                    assert_eq!(
                        input.clone().ln(),
                        Err(hyperlattice::Problem::NotANumber),
                        "ln: {}, scale {scale}, abort {active}",
                        case.certificate
                    );
                    assert_eq!(
                        input.clone().log10(),
                        Err(hyperlattice::Problem::NotANumber),
                        "log10: {}, scale {scale}, abort {active}",
                        case.certificate
                    );
                }
                if domains.asin_acos == DomainStatus::Invalid {
                    assert_eq!(
                        input.clone().asin(),
                        Err(hyperlattice::Problem::NotANumber),
                        "asin: {}, scale {scale}, abort {active}",
                        case.certificate
                    );
                    assert_eq!(
                        input.acos(),
                        Err(hyperlattice::Problem::NotANumber),
                        "acos: {}, scale {scale}, abort {active}",
                        case.certificate
                    );
                }
                // The scalar does not mutate the caller's cancellation flag.
                assert_eq!(signal.load(Ordering::Relaxed), active);
            }
        }
    }
}

/// Check a fixture identity at the integration suite's binary precision floor.
/// Report the recipe on failure. Overlap alone leaves the identity unresolved.
fn assert_consistent_real(left: &Real, right: &Real, context: &str) {
    representation_checks::assert_consistent_with_equality(left, right, -160, context);
}

/// A rational midpoint of a finer π enclosure lies inside the test
/// enclosure. Rationality still rules out equality in either harness.
fn overlapping_unequal_pair(precision: i32) -> (Real, Real) {
    let pi = Real::pi();
    let [lo, hi] = pi.certified_rational_interval(-200).unwrap();
    let midpoint = (lo + hi) / Rational::from(2);
    let [lo, hi] = pi.certified_rational_interval(precision).unwrap();
    assert!(lo <= midpoint && midpoint <= hi);
    let rational = Real::from(midpoint);
    assert_eq!(
        pi.certified_eq_until(&rational, precision).as_bool(),
        Some(false)
    );
    (pi, rational)
}

/// A proved inequality must stop the integration check before overlap.
#[test]
#[should_panic(expected = "certified inequality")]
fn overlapping_bounds_cannot_override_proved_inequality() {
    let (pi, rational) = overlapping_unequal_pair(-160);
    assert_consistent_real(&pi, &rational, "pi and a rational midpoint");
}

/// Exercise the exact assertion used by the fuzz callback at its own floor.
#[cfg(feature = "arbitrary")]
#[test]
#[should_panic(expected = "certified inequality")]
fn fuzz_overlap_cannot_override_proved_inequality() {
    let (pi, rational) = overlapping_unequal_pair(-128);
    representation_fuzz::assert_real_consistent(&pi, &rational);
}

/// All 26 rotations on 22 fixed and four opaque positions cover each ordered
/// pair exactly once. Check the wraparound for the remaining byte values too.
#[test]
fn representation_strides_cover_every_fuzz_pair() {
    let indices: Vec<_> = (0..26).collect();
    let mut visited = std::collections::BTreeSet::new();
    for stride in 0..=u8::MAX {
        let data = [stride];
        let pairs = representation_checks::rotated_pairs(&indices, &data);
        let mut count = 0;
        for (i, (&left, &right)) in pairs.enumerate() {
            count += 1;
            assert_eq!(left, i);
            assert_eq!(right, (i + usize::from(stride)) % indices.len());
            if usize::from(stride) < indices.len() {
                assert!(visited.insert((left, right)));
            }
        }
        assert_eq!(count, indices.len());
    }
    assert_eq!(visited.len(), indices.len().pow(2));
}

/// Replay one eight-byte input per partner rotation plus the all-zero
/// controls through the derived decoder and the same body as libFuzzer.
#[cfg(feature = "arbitrary")]
#[test]
fn every_rotation_crosses_the_representation_fuzz_callback() {
    use arbitrary::{Arbitrary, Unstructured};
    use representation_fuzz::{Input, exercise};

    let replay = |bytes: [u8; 8]| {
        assert_eq!(Input::size_hint(0).0, bytes.len());
        let input = Input::arbitrary_take_rest(Unstructured::new(&bytes)).unwrap();
        assert_eq!(input.representation_stride, bytes[4]);
        exercise(input);
    };
    replay([0; 8]);
    for i in 0..26 {
        replay([
            if i % 2 == 0 { 1 } else { 255 },
            17,
            0,
            6,
            i,
            i % 8,
            i % 6,
            i % 9,
        ]);
    }
}

/// Apply assert_consistent_real to three corresponding lanes, retaining its enclosure-overlap fallback.
///
/// No vector-level norm or exact equality certificate is asserted.
fn assert_vector3(left: &Vector3, right: &Vector3, context: &str) {
    for axis in 0..3 {
        assert_consistent_real(&left[axis], &right[axis], context);
    }
}

/// Apply assert_consistent_real in x, y, z order, retaining its enclosure-overlap fallback.
fn assert_point3(left: &Point3, right: &Point3, context: &str) {
    assert_consistent_real(&left.x, &right.x, context);
    assert_consistent_real(&left.y, &right.y, context);
    assert_consistent_real(&left.z, &right.z, context);
}

/// Exercise selected scalar, complex, vector, point, matrix, and projective operations for each recipe.
///
/// Assert 22 recipes, each expected public kind, and all eight observed kinds. Check
/// complex norm/self-division, dot/wedge/cross identities, translations, diagonal
/// inverse composition, coordinate-plane intersection, and homogeneous normalization.
/// Several comparisons use the permissive scalar helper. Shared-kernel identities
/// and carrier consumption do not establish every operation's exact closure.
#[test]
fn every_real_certificate_crosses_every_lattice_carrier() {
    let cases = representation_cases();
    assert_eq!(
        cases.len(),
        22,
        "update the private Real certificate matrix"
    );

    let mut observed_kinds = [false; 8];
    for case in &cases {
        let context = case.certificate;
        let value = &case.value;
        assert_eq!(
            value.detailed_facts().symbolic.kind,
            case.public_kind,
            "{context} recipe drifted"
        );
        observed_kinds[structural_kind_index(case.public_kind)] = true;

        let complex = Complex::new(value.clone(), Real::one());
        assert_consistent_real(
            &complex.norm_squared(),
            &(value * value + Real::one()),
            context,
        );
        assert_eq!(complex.clone().powi(1).expect("positive power"), complex);
        let complex_round_trip =
            (complex.clone() / complex.clone()).expect("representative complex is nonzero");
        assert_consistent_real(&complex_round_trip.re, &Real::one(), context);
        assert_consistent_real(&complex_round_trip.im, &Real::zero(), context);

        let vector2 = Vector2::new([value.clone(), Real::one()]);
        let reverse2 = Vector2::new([Real::one(), value.clone()]);
        assert_consistent_real(&vector2.dot(&reverse2), &reverse2.dot(&vector2), context);
        assert_consistent_real(
            &dot2([&vector2[0], &vector2[1]], [&reverse2[0], &reverse2[1]]),
            &vector2.dot(&reverse2),
            context,
        );
        assert_consistent_real(
            &wedge2([&vector2[0], &vector2[1]], [&reverse2[0], &reverse2[1]]),
            &vector2.wedge(&reverse2),
            context,
        );
        assert_eq!(
            squared_distance2([&vector2[0], &vector2[1]], [&vector2[0], &vector2[1]]),
            Real::zero()
        );
        assert_eq!(
            vector2.structural_facts().symbolic_dependencies,
            value.detailed_facts().symbolic.dependencies
        );

        let vector3 = Vector3::new([value.clone(), Real::one(), Real::from(2)]);
        let reverse3 = Vector3::new([Real::from(2), value.clone(), Real::one()]);
        assert_consistent_real(&vector3.dot(&reverse3), &reverse3.dot(&vector3), context);
        assert_vector3(
            &vector3.cross(&reverse3),
            &-reverse3.cross(&vector3),
            context,
        );

        let vector4 = Vector4::new([value.clone(), Real::one(), Real::from(2), Real::one()]);
        assert_eq!(Matrix4::identity() * vector4.clone(), vector4);

        let point2 = Point2::new(value.clone(), Real::one());
        let translated2 = point2.clone() + Vector2::new([Real::from(2), Real::from(-3)]);
        let displacement = translated2 - point2.clone();
        assert_consistent_real(&displacement[0], &Real::from(2), context);
        assert_consistent_real(&displacement[1], &Real::from(-3), context);
        assert_eq!(
            Point2::centroid(std::slice::from_ref(&point2)),
            Some(point2)
        );

        let point3 = Point3::new(value.clone(), Real::one(), Real::from(2));
        let translation =
            Matrix4::affine_translation([value.clone(), Real::from(3), Real::from(-4)]);
        let translated3 = translation
            .transform_point3(&point3)
            .expect("affine point remains finite");
        let restored3 =
            Matrix4::affine_translation_inverse([value.clone(), Real::from(3), Real::from(-4)])
                .transform_point3(&translated3)
                .expect("inverse affine point remains finite");
        assert_point3(&restored3, &point3, context);

        let diagonal_entries = [value.clone(), Real::from(2), Real::from(3)];
        let diagonal3 = Matrix3::diagonal(diagonal_entries.clone());
        assert_consistent_real(&diagonal3.determinant(), &(value * Real::from(6)), context);
        let matrix3_round_trip = diagonal3.clone()
            * Matrix3::diagonal_inverse(diagonal_entries)
                .expect("all diagonal entries are nonzero");
        for row in 0..3 {
            #[allow(
                clippy::needless_range_loop,
                reason = "Clippy 1.100 extended this lint; the index loop is kept so generated code is unchanged"
            )]
            for column in 0..3 {
                assert_consistent_real(
                    &matrix3_round_trip[row][column],
                    &Matrix3::identity()[row][column],
                    context,
                );
            }
        }

        let plane_x = ProjectivePlane3::new(
            Point3::new(Real::one(), Real::zero(), Real::zero()),
            -value.clone(),
        );
        let plane_y = ProjectivePlane3::new(
            Point3::new(Real::zero(), Real::one(), Real::zero()),
            Real::from(-1),
        );
        let plane_z = ProjectivePlane3::new(
            Point3::new(Real::zero(), Real::zero(), Real::one()),
            Real::from(-2),
        );
        let intersection = intersect_three_planes(&plane_x, &plane_y, &plane_z);
        let affine = intersection
            .to_affine_point()
            .expect("coordinate planes meet at a finite point");
        assert_point3(&affine, &point3, context);

        let homogeneous = HomogeneousPoint3::new(
            value * Real::from(2),
            value * Real::from(3),
            value.clone(),
            value.clone(),
        );
        let affine = homogeneous
            .to_affine_point()
            .expect("positive representative is a nonzero weight");
        assert_point3(
            &affine,
            &Point3::new(Real::from(2), Real::from(3), Real::one()),
            context,
        );
    }

    assert_eq!(observed_kinds, [true; 8], "missing public Real kind");
}

/// Exercise all 22×22 ordered pairs through dot/wedge, complex multiplication, and matrix identity.
///
/// Vector dot symmetry, wedge antisymmetry, and complex commutativity use the scalar
/// helper's exact-certificate-or-overlap criterion. Matrix identity uses structural
/// equality. No pairwise general matrix inversion or projective intersection is tested.
#[test]
fn every_ordered_pair_of_real_certificates_crosses_lattice_arithmetic() {
    let cases = representation_cases();
    for left in &cases {
        for right in &cases {
            let context = format!("{} with {}", left.certificate, right.certificate);
            let lhs2 = Vector2::new([left.value.clone(), right.value.clone()]);
            let rhs2 = Vector2::new([right.value.clone(), left.value.clone()]);
            assert_consistent_real(&lhs2.dot(&rhs2), &rhs2.dot(&lhs2), &context);
            assert_consistent_real(&lhs2.wedge(&rhs2), &-rhs2.wedge(&lhs2), &context);

            let lhs3 = Vector3::new([left.value.clone(), right.value.clone(), Real::one()]);
            let rhs3 = Vector3::new([right.value.clone(), Real::one(), left.value.clone()]);
            assert_consistent_real(&lhs3.dot(&rhs3), &rhs3.dot(&lhs3), &context);

            let complex_left = Complex::new(left.value.clone(), right.value.clone());
            let complex_right = Complex::new(right.value.clone(), left.value.clone());
            let forward = &complex_left * &complex_right;
            let reverse = &complex_right * &complex_left;
            assert_consistent_real(&forward.re, &reverse.re, &context);
            assert_consistent_real(&forward.im, &reverse.im, &context);

            let matrix = Matrix3::new([
                [left.value.clone(), Real::one(), Real::zero()],
                [Real::zero(), right.value.clone(), Real::one()],
                [Real::one(), Real::zero(), Real::one()],
            ]);
            assert_eq!(Matrix3::identity() * matrix.clone(), matrix);
        }
    }
}

/// Compare the benchmark tuple with the expanded polynomials for the
/// dot product, the two nonzero determinant terms and (x+i)³. Require
/// consistency at the integration floor even for opaque scalar recipes.
#[test]
fn benchmark_products_follow_the_fixture_formulas() {
    let cases = representation_cases();
    assert_eq!(cases.len(), 22);
    for case in cases {
        let x = case.value;
        let (dot, determinant, cube) = representation_products::evaluate(x.clone());
        let square = &x * &x;
        assert_consistent_real(&dot, &(&square + Real::from(5)), case.certificate);
        assert_consistent_real(
            &determinant,
            &(&x * Real::from(6) + Real::one()),
            case.certificate,
        );
        assert_consistent_real(
            &cube.re,
            &(&x * (&square - Real::from(3))),
            case.certificate,
        );
        assert_consistent_real(
            &cube.im,
            &(square * Real::from(3) - Real::one()),
            case.certificate,
        );
    }
}

/// Check each recipe's serialized tag, restored public kind, and scalar comparison after JSON reload.
///
/// Accept string tags or single-variant objects. An invalid class name must
/// report the complete ordered list of 22 variants. Restored values use the
/// bounded consistency check. This does not test deterministic bytes or
/// fresh-process replay.
#[cfg(feature = "serde")]
#[test]
fn serialized_certificate_tags_make_the_private_inventory_drift_detecting() {
    let mut observed = Vec::new();
    for case in representation_cases() {
        let json: serde_json::Value =
            serde_json::from_str(&case.value.to_json()).expect("valid serialized Real");
        let class = json
            .get("class")
            .expect("serialized Real retains its certificate");
        let class_name = match class {
            serde_json::Value::String(name) => name.as_str(),
            serde_json::Value::Object(fields) if fields.len() == 1 => fields
                .keys()
                .next()
                .expect("single-variant object has one key"),
            _ => panic!(
                "unexpected serialized class for {}: {class}",
                case.certificate
            ),
        };
        assert_eq!(class_name, case.certificate, "certificate recipe drifted");
        observed.push(case.certificate);

        let restored = Real::from_json(&case.value.to_json()).expect("valid Real JSON");
        assert_eq!(
            restored.detailed_facts().symbolic.kind,
            case.public_kind,
            "{} round trip",
            case.certificate
        );
        assert_consistent_real(&restored, &case.value, case.certificate);
    }

    let error = serde_json::from_value::<Real>(serde_json::json!({
        "rational": Rational::one(),
        "class": "__hyperlattice_real_class_probe__",
        "computable": null
    }))
    .expect_err("an unknown private Real class must be rejected")
    .to_string();
    let expected = [
        "One",
        "Pi",
        "PiPow",
        "PiInv",
        "PiExp",
        "PiInvExp",
        "PiSqrt",
        "ConstProduct",
        "ConstOffset",
        "ConstProductSqrt",
        "Sqrt",
        "Exp",
        "Ln",
        "LnAffine",
        "LnProduct",
        "Log10",
        "Log2",
        "Pow10",
        "Pow2",
        "SinPi",
        "TanPi",
        "Irrational",
    ];
    serde_variants::assert_inventory(&error, &expected, "private Real class inventory drifted");
    assert_eq!(observed, expected, "private class recipe inventory drifted");
}

/// Exercise six aggregate Arbitrary implementations with three fixed byte streams.
///
/// The streams target finite zero f64, nonfinite f64 sanitized to zero, and zero i128
/// imports. Generation must succeed for Complex, Vector2/3/4, and Matrix3/4; norms or
/// facts are then computed without value assertions. This checks usable construction,
/// not a distribution, nonzero data, symbolic certificates, or geometric validity.
#[cfg(feature = "arbitrary")]
#[test]
fn every_lattice_arbitrary_implementation_accepts_float_and_integer_storage_paths() {
    use arbitrary::{Arbitrary, Unstructured};

    /// Decode one Arbitrary value from a fresh byte cursor, panicking if generation fails.
    ///
    /// The higher-ranked bound permits any cursor lifetime; trailing bytes are not checked
    /// and no minimum-consumption or output-value assertion is made.
    fn generate<T>(bytes: &[u8]) -> T
    where
        for<'a> T: Arbitrary<'a>,
    {
        T::arbitrary(&mut Unstructured::new(bytes)).expect("sufficient arbitrary input")
    }

    // `arbitrary_real` consumes a one-byte 1:2 choice, followed by either an
    // eight-byte float or sixteen-byte integer. These blocks deliberately hit
    // finite float, non-finite-to-zero, and integer storage paths for every
    // lattice-owned implementation.
    let finite_float = vec![0_u8; 1024];
    let mut nonfinite_float = Vec::with_capacity(1024);
    let mut integer = Vec::with_capacity(2048);
    for _ in 0..128 {
        nonfinite_float.push(0);
        nonfinite_float.extend([0xff; 8]);
        integer.push(1);
        integer.extend([0; 16]);
    }

    for bytes in [&finite_float, &nonfinite_float, &integer] {
        let complex: Complex = generate(bytes);
        let vector2: Vector2 = generate(bytes);
        let vector3: Vector3 = generate(bytes);
        let vector4: Vector4 = generate(bytes);
        let matrix3: Matrix3 = generate(bytes);
        let matrix4: Matrix4 = generate(bytes);

        let _ = complex.norm_squared();
        let _ = vector2.structural_facts();
        let _ = vector3.structural_facts();
        let _ = vector4.structural_facts();
        let _ = matrix3.structural_facts();
        let _ = matrix4.structural_facts();
    }
}
