//! A finite scalar-representation corpus exercised through Hyperlattice carriers.
//!
//! The 22 positive recipes name the current private Hyperreal certificate variants
//! and cover its eight public structural kinds. Selected carrier operations and all
//! 484 ordered recipe pairs are exercised, not every value or operation in those
//! families. Tests use both structural assertions and `assert_consistent_real`, whose
//! fallback checks overlapping enclosures when equality and difference sign are both undecided.
//!
//! Feature-gated tests inspect serialized tags and exercise three Arbitrary byte
//! patterns. These checks do not establish general exact replay, fresh-process
//! validation, cancellation responsiveness, or exhaustive generator coverage.

use hyperlattice::{
    Complex, HomogeneousPoint3, Matrix3, Matrix4, Point2, Point3, ProjectivePlane3, Rational, Real,
    Vector2, Vector3, Vector4, dot2, intersect_three_planes, squared_distance2, wedge2,
};
use hyperreal::{RealSign, StructuralKind};

/// One positive scalar recipe with its expected private tag and coarser public kind.
///
/// The tag is a test label until the serde-enabled test inspects the serialized class;
/// public structural kinds alone cannot distinguish every private representation.
#[derive(Clone)]
struct RepresentationCase {
    /// Expected serialized private Class variant name, also used in assertion diagnostics.
    certificate: &'static str,
    /// Expected coarser symbolic category returned by the scalar fact API.
    public_kind: StructuralKind,
    /// Exact scalar expression supplied to carrier constructions and pairwise arithmetic.
    value: Real,
}

/// Construct an exact signed rational Real from an i64 numerator and nonzero u64 denominator.
///
/// Panics on a zero denominator; the fixed recipe calls supply two, five, or seven.
fn fraction(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

/// Build 22 positive representatives spanning the current named private certificates.
///
/// Recipes include rational 3/2; pi powers, reciprocal, exponential/root products and
/// pi-3; sqrt(2); exp(2); logarithms and products; base-two/ten powers of 1/7; sin(pi/5),
/// tan(pi/5); and opaque sin(1). Logarithm/reciprocal constructions expect valid domains.
/// This finite vocabulary is maintained manually, not generated from the Class enum.
fn representation_cases() -> Vec<RepresentationCase> {
    let pi = Real::pi();
    let e = Real::e();
    let pi_squared = &pi * &pi;
    let sqrt_two = Real::from(2).sqrt().expect("positive radicand");
    let ln_two = Real::from(2).ln().expect("positive logarithm input");
    let ln_three = Real::from(3).ln().expect("positive logarithm input");

    vec![
        RepresentationCase {
            certificate: "One",
            public_kind: StructuralKind::ExactRational,
            value: fraction(3, 2),
        },
        RepresentationCase {
            certificate: "Pi",
            public_kind: StructuralKind::PiLike,
            value: pi.clone(),
        },
        RepresentationCase {
            certificate: "PiPow",
            public_kind: StructuralKind::PiLike,
            value: pi_squared.clone(),
        },
        RepresentationCase {
            certificate: "PiInv",
            public_kind: StructuralKind::PiLike,
            value: pi.clone().inverse().expect("pi is nonzero"),
        },
        RepresentationCase {
            certificate: "PiExp",
            public_kind: StructuralKind::ExpLike,
            value: &pi * &e,
        },
        RepresentationCase {
            certificate: "PiInvExp",
            public_kind: StructuralKind::ExpLike,
            value: (&e / &pi).expect("pi is nonzero"),
        },
        RepresentationCase {
            certificate: "PiSqrt",
            public_kind: StructuralKind::SqrtLike,
            value: &pi * &sqrt_two,
        },
        RepresentationCase {
            certificate: "ConstProduct",
            public_kind: StructuralKind::ProductConstant,
            value: &pi_squared * &e,
        },
        RepresentationCase {
            certificate: "ConstOffset",
            public_kind: StructuralKind::ProductConstant,
            value: &pi - Real::from(3),
        },
        RepresentationCase {
            certificate: "ConstProductSqrt",
            public_kind: StructuralKind::ProductConstant,
            value: &(&pi_squared * &e) * &sqrt_two,
        },
        RepresentationCase {
            certificate: "Sqrt",
            public_kind: StructuralKind::SqrtLike,
            value: sqrt_two,
        },
        RepresentationCase {
            certificate: "Exp",
            public_kind: StructuralKind::ExpLike,
            value: Real::from(2).exp().expect("finite exponential"),
        },
        RepresentationCase {
            certificate: "Ln",
            public_kind: StructuralKind::LogLike,
            value: ln_three.clone(),
        },
        RepresentationCase {
            certificate: "LnAffine",
            public_kind: StructuralKind::LogLike,
            value: (Real::from(2) * &e).ln().expect("positive logarithm input"),
        },
        RepresentationCase {
            certificate: "LnProduct",
            public_kind: StructuralKind::LogLike,
            value: &ln_two * &ln_three,
        },
        RepresentationCase {
            certificate: "Log10",
            public_kind: StructuralKind::LogLike,
            value: Real::from(2).log10().expect("positive logarithm input"),
        },
        RepresentationCase {
            certificate: "Log2",
            public_kind: StructuralKind::LogLike,
            value: Real::from(3).log2().expect("positive logarithm input"),
        },
        RepresentationCase {
            certificate: "Pow10",
            public_kind: StructuralKind::ExpLike,
            value: fraction(1, 7)
                .exp10()
                .expect("finite rational base-ten power"),
        },
        RepresentationCase {
            certificate: "Pow2",
            public_kind: StructuralKind::ExpLike,
            value: fraction(1, 7)
                .exp2()
                .expect("finite rational base-two power"),
        },
        RepresentationCase {
            certificate: "SinPi",
            public_kind: StructuralKind::TrigExact,
            value: fraction(1, 5).sin_pi(),
        },
        RepresentationCase {
            certificate: "TanPi",
            public_kind: StructuralKind::TrigExact,
            value: fraction(1, 5)
                .tan_pi()
                .expect("one fifth of a turn is not a tangent pole"),
        },
        RepresentationCase {
            certificate: "Irrational",
            public_kind: StructuralKind::ComputableOpaque,
            value: Real::one().sin(),
        },
    ]
}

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

/// Check whether the bounded scalar evidence is consistent with an expected identity.
/// A certified difference rules it out. For two undecided predicates, require
/// both enclosures to exist and intersect at the suite's binary precision floor.
fn consistent_real(left: &Real, right: &Real) -> bool {
    if let Some(equal) = left.certified_eq_until(right, -160).as_bool() {
        return equal;
    }
    if let Some(sign) = (left - right).certified_sign_until(-160).sign() {
        return sign == RealSign::Zero;
    }
    match (
        left.certified_rational_interval(-160),
        right.certified_rational_interval(-160),
    ) {
        (Some([lo, hi]), Some([other_lo, other_hi])) => lo <= other_hi && other_lo <= hi,
        _ => false,
    }
}

/// Identify the failing representation recipe when a scalar comparison fails.
fn assert_consistent_real(left: &Real, right: &Real, context: &str) {
    assert!(
        consistent_real(left, right),
        "{context}: inconsistent scalar values {left:?} and {right:?}"
    );
}

/// A fine rational midpoint shares a coarse enclosure with π, but its
/// rationality proves that it differs from π.
#[test]
fn overlapping_bounds_cannot_override_proved_inequality() {
    let pi = Real::pi();
    let [lo, hi] = pi.certified_rational_interval(-200).unwrap();
    let midpoint = (lo + hi) / Rational::from(2);
    let [lo, hi] = pi.certified_rational_interval(-160).unwrap();
    assert!(lo <= midpoint && midpoint <= hi);
    let rational = Real::from(midpoint);
    assert_eq!(
        pi.certified_eq_until(&rational, -160).as_bool(),
        Some(false)
    );
    assert!(!consistent_real(&pi, &rational));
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

/// Check each recipe's serialized tag, restored public kind, and scalar comparison after JSON reload.
///
/// Accept string tags or single-variant objects; an invalid class name must be
/// rejected with a message containing all 22 expected names. This checks presence,
/// not absence of extra variants. Restored values use the enclosure-overlap fallback;
/// serialization byte determinism and fresh-process exact replay are not asserted.
#[cfg(feature = "serde")]
#[test]
fn serialized_certificate_tags_make_the_private_inventory_drift_detecting() {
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
    for expected in [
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
    ] {
        assert!(
            error.contains(expected),
            "serde inventory omitted {expected}: {error}"
        );
    }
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
