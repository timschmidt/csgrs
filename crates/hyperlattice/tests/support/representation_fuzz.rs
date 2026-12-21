//! Decoded Hyperlattice representation workload shared by libFuzzer and deterministic replay.

use crate::{representation_checks, representations};
use arbitrary::Arbitrary;
use hyperlattice::{
    Complex, HomogeneousPoint3, Matrix3, Matrix4, Point2, Point3, ProjectivePlane3, Vector2,
    Vector3, Vector4, dot2, intersect_three_planes, squared_distance2, wedge2,
};
use hyperreal::{Rational, Real, StructuralKind};

/// Decoded controls for this target; field order determines input consumption and the generated fixtures.
#[derive(Clone, Copy, Debug, Arbitrary)]
pub(crate) struct Input {
    /// Integer scale in -128..=127, with zero replaced by one.
    scale: i8,
    /// Signed numerator for the exact offset rational.
    offset_numerator: i16,
    /// Denominator minus one, giving a positive denominator in 1..=256.
    offset_denominator: u8,
    /// Rotating partner index reduced modulo 26; all partners are reachable across inputs.
    pub(crate) representation_stride: u8,
    /// Selects one through eight graph updates via remainder modulo eight.
    graph_depth: u8,
    /// Starting opcode for a six-operation cyclic update sequence.
    graph_opcode: u8,
    /// Selects a positive complex integer power in 1..=9.
    exponent: u8,
}

/// Apply one decoded scale and rotation to all 26 recipes. Check selected
/// carrier identities and exercise the remaining constructions for panics.
/// The scale is nonzero and the imaginary unit keeps the divisor nonzero.
/// Graph depth limits construction rounds only. Run with external resource
/// controls when extending the corpus to arbitrary inputs.
pub(crate) fn exercise(input: Input) {
    let scale = Real::from(if input.scale == 0 { 1 } else { input.scale });
    let offset = rational(input.offset_numerator, input.offset_denominator);
    let mut values = representative_values();
    values.extend(opaque_graph_values(input.graph_depth, input.graph_opcode));
    let values: Vec<_> = values
        .into_iter()
        .map(|value| value * scale.clone())
        .collect();
    assert_eq!(values.len(), 26);
    let exponent = i64::from(input.exponent % 9) + 1;

    for (left, right) in
        representation_checks::rotated_pairs(&values, &[input.representation_stride])
    {
        let scalar_sum = left + right;
        let scalar_product = left * right;
        let _ = scalar_sum.detailed_facts();
        let _ = scalar_product.certified_rational_interval(-96);

        let complex_left = Complex::new(left.clone(), Real::one());
        let complex_right = Complex::new(right.clone(), offset.clone());
        let product = &complex_left * &complex_right;
        assert_complex_consistent(&product, &(&complex_right * &complex_left));
        let _ = complex_left.clone().powi(exponent).expect("positive power");
        let quotient = (complex_left.clone() / complex_left)
            .expect("imaginary unit component makes the divisor nonzero");
        assert_real_consistent(&quotient.re, &Real::one());
        assert_real_consistent(&quotient.im, &Real::zero());

        let vector2 = Vector2::new([left.clone(), right.clone()]);
        let reverse2 = Vector2::new([right.clone(), left.clone()]);
        assert_real_consistent(&vector2.dot(&reverse2), &reverse2.dot(&vector2));
        assert_real_consistent(
            &dot2([&vector2[0], &vector2[1]], [&reverse2[0], &reverse2[1]]),
            &vector2.dot(&reverse2),
        );
        assert_real_consistent(
            &wedge2([&vector2[0], &vector2[1]], [&reverse2[0], &reverse2[1]]),
            &vector2.wedge(&reverse2),
        );
        assert_eq!(
            squared_distance2([&vector2[0], &vector2[1]], [&vector2[0], &vector2[1]]),
            Real::zero()
        );

        let vector3 = Vector3::new([left.clone(), right.clone(), Real::one()]);
        let reverse3 = Vector3::new([right.clone(), Real::one(), left.clone()]);
        assert_real_consistent(&vector3.dot(&reverse3), &reverse3.dot(&vector3));
        let forward_cross = vector3.cross(&reverse3);
        let reverse_cross = -reverse3.cross(&vector3);
        for axis in 0..3 {
            assert_real_consistent(&forward_cross[axis], &reverse_cross[axis]);
        }

        let vector4 = Vector4::new([left.clone(), right.clone(), offset.clone(), Real::one()]);
        assert_eq!(Matrix4::identity() * vector4.clone(), vector4);

        let point2 = Point2::new(left.clone(), right.clone());
        let moved2 = point2.clone() + Vector2::new([offset.clone(), Real::one()]);
        let displacement = moved2 - point2;
        assert_real_consistent(&displacement[0], &offset);
        assert_real_consistent(&displacement[1], &Real::one());

        let matrix3 = Matrix3::new([
            [left.clone(), Real::one(), Real::zero()],
            [Real::zero(), right.clone(), Real::one()],
            [Real::one(), Real::zero(), Real::one()],
        ]);
        assert_eq!(Matrix3::identity() * matrix3.clone(), matrix3);
        let _ = matrix3.determinant().detailed_facts();

        let point3 = Point3::new(left.clone(), right.clone(), offset.clone());
        let translation = Matrix4::affine_translation([right.clone(), offset.clone(), Real::one()]);
        let transformed = translation
            .transform_point3(&point3)
            .expect("affine translation has unit homogeneous weight");
        let restored =
            Matrix4::affine_translation_inverse([right.clone(), offset.clone(), Real::one()])
                .transform_point3(&transformed)
                .expect("inverse affine translation has unit homogeneous weight");
        assert_point3_consistent(&restored, &point3);

        // Keep the representations in plane coefficients while an exact
        // coordinate-plane schedule supplies a finite, stable oracle.
        let plane_x = ProjectivePlane3::new(
            Point3::new(Real::one(), Real::zero(), Real::zero()),
            -left.clone(),
        );
        let plane_y = ProjectivePlane3::new(
            Point3::new(Real::zero(), Real::one(), Real::zero()),
            -right.clone(),
        );
        let plane_z = ProjectivePlane3::new(
            Point3::new(Real::zero(), Real::zero(), Real::one()),
            -offset.clone(),
        );
        let homogeneous = intersect_three_planes(&plane_x, &plane_y, &plane_z);
        let affine = homogeneous
            .to_affine_point()
            .expect("coordinate planes have unit homogeneous weight");
        assert_point3_consistent(&affine, &point3);

        let explicit_homogeneous =
            HomogeneousPoint3::new(left.clone(), right.clone(), offset.clone(), Real::one());
        assert_point3_consistent(
            &explicit_homogeneous
                .to_affine_point()
                .expect("explicit point has unit weight"),
            &point3,
        );
    }
}

/// Construct numerator/(denominator+1) exactly, with denominator in 1..=256; the positive denominator justifies the expect.
fn rational(numerator: i16, denominator: u8) -> Real {
    Real::new(
        Rational::fraction(i64::from(numerator), u64::from(denominator) + 1)
            .expect("nonzero fuzz denominator"),
    )
}

/// Construct 22 fixed scalar recipes and assert their ordered public structural kinds.
///
/// Recipes span rational, pi powers/inverse, products/offsets, roots, exponentials,
/// logarithms, rational-angle trig, and opaque sin(1), covering eight public kinds.
/// The assertions do not inspect unique private classes. Fixed-domain expects can
/// panic on regressions. Scaling happens later and its resulting kind is not asserted.
fn representative_values() -> Vec<Real> {
    let cases = representations::optimized_certificate_representatives();
    assert_eq!(cases.len(), 22, "update the private Real class corpus");
    assert_eq!(
        cases
            .iter()
            .map(|case| case.public_kind)
            .collect::<Vec<_>>(),
        vec![
            StructuralKind::ExactRational,
            StructuralKind::PiLike,
            StructuralKind::PiLike,
            StructuralKind::PiLike,
            StructuralKind::ExpLike,
            StructuralKind::ExpLike,
            StructuralKind::SqrtLike,
            StructuralKind::ProductConstant,
            StructuralKind::ProductConstant,
            StructuralKind::ProductConstant,
            StructuralKind::SqrtLike,
            StructuralKind::ExpLike,
            StructuralKind::LogLike,
            StructuralKind::LogLike,
            StructuralKind::LogLike,
            StructuralKind::LogLike,
            StructuralKind::LogLike,
            StructuralKind::ExpLike,
            StructuralKind::ExpLike,
            StructuralKind::TrigExact,
            StructuralKind::TrigExact,
            StructuralKind::ComputableOpaque,
        ]
    );
    cases
        .into_iter()
        .map(|case| {
            assert_eq!(
                case.value.detailed_facts().symbolic.kind,
                case.public_kind,
                "{}",
                case.certificate
            );
            case.value
        })
        .collect()
}

/// Build sin(e), cos(e), their norm-minus-one identity, and a recursive shared expression.
///
/// The identity is mathematically zero but must still report ComputableOpaque here.
/// The recursive recipe starts at sin(e)+cos(e) and applies 1–8 cyclic updates among
/// sin, cos, exp, square-plus-sine, plus-cosine, and multiply-sine-minus-cosine. All
/// four outputs must report ComputableOpaque. Construction depth does not bound
/// subsequent evaluation cost; exponential expects are not resource certificates.
fn opaque_graph_values(depth_seed: u8, opcode_seed: u8) -> Vec<Real> {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let identity_residual = &sine * &sine + &cosine * &cosine - Real::one();
    let mut recursive = &sine + &cosine;

    // Vary a finite-depth shared graph; this bounds recipe rounds, not evaluation
    // work. The 22 fixed recipes do not enumerate arbitrary opaque expressions.
    for level in 0..=usize::from(depth_seed % 8) {
        recursive = match (usize::from(opcode_seed) + level) % 6 {
            0 => recursive.sin(),
            1 => recursive.cos(),
            2 => recursive.exp().expect("bounded finite graph exponential"),
            3 => &recursive * &recursive + &sine,
            4 => &recursive + &cosine,
            5 => (&recursive * &sine) - &cosine,
            _ => unreachable!(),
        };
    }

    let values = vec![sine, cosine, identity_residual, recursive];
    assert!(
        values.iter().all(|value| {
            value.detailed_facts().symbolic.kind == StructuralKind::ComputableOpaque
        })
    );
    values
}

/// Apply assert_real_consistent to real then imaginary components; its interval-overlap fallback does not certify complex equality.
fn assert_complex_consistent(left: &Complex, right: &Complex) {
    assert_real_consistent(&left.re, &right.re);
    assert_real_consistent(&left.im, &right.im);
}

/// Apply assert_real_consistent to x,y,z in order; successful overlap checks alone do not certify point identity or incidence.
fn assert_point3_consistent(left: &Point3, right: &Point3) {
    assert_real_consistent(&left.x, &right.x);
    assert_real_consistent(&left.y, &right.y);
    assert_real_consistent(&left.z, &right.z);
}

/// Check consistency at the fuzz precision floor. Reject a proved
/// inequality before considering overlap for an unresolved identity.
pub(crate) fn assert_real_consistent(left: &Real, right: &Real) {
    representation_checks::assert_consistent_with_equality(
        left,
        right,
        -128,
        "lattice fuzz identity",
    );
}
