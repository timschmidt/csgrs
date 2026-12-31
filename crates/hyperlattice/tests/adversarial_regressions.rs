//! Fixed regressions for domain checks, exact cancellation and homogeneous incidence.
//!
//! The exact duplicate-row cases require DivideByZero. Warming and
//! wrapper comparisons use shared implementation paths. The algebraic incidence test
//! reconstructs a plane expression in-process; it performs no serialized replay.

/// Shared exact rational, scalar-status and abort fixtures used by this integration target.
mod common;

use common::{frac, r, unknown_zero};
use hyperlattice::{
    Complex, HomogeneousLine3, Matrix3, Matrix4, Point3, Problem, ProjectivePlane3, Real, Vector3,
    Vector4, ZeroKnowledge,
};

/// Checks known-zero and unknown complex-divisor errors and unknown-base rejection at exponent zero.
///
/// Both ordinary and checked complex powi(0) require a known nonzero base, unlike
/// the matrix zero-power convention exercised below.
#[test]
fn complex_zero_and_unknown_norms_are_rejected_by_checked_division() {
    let zero = Complex::zero();
    let numerator = Complex::new(r(1), r(2));
    assert_eq!(
        numerator.clone().div_checked(zero),
        Err(Problem::DivideByZero)
    );

    let unknown = Complex::new(unknown_zero(), r(0));
    assert_eq!(
        numerator.div_checked(unknown.clone()),
        Err(Problem::UnknownZero)
    );
    assert_eq!(unknown.clone().powi(0), Err(Problem::UnknownZero));
    assert_eq!(unknown.powi_checked(0), Err(Problem::UnknownZero));
}

/// Checks a singular matrix's zero power is identity while negative powers reject it.
///
/// Duplicate rational rows give a proved zero determinant in both inverse paths.
#[test]
fn matrix_power_edges_do_not_hide_domain_errors() {
    let singular = Matrix3::new([[r(1), r(2), r(3)], [r(1), r(2), r(3)], [r(0), r(0), r(1)]]);

    assert_eq!(singular.clone().powi(0).unwrap(), Matrix3::identity());
    assert_eq!(singular.clone().powi(-1), Err(Problem::DivideByZero));
    assert_eq!(singular.powi_checked(-2), Err(Problem::DivideByZero));
}

/// Uses the recognized π-π cancellation to construct duplicate rows, then checks zero determinant knowledge and inverse rejection.
///
/// The checked inverse must preserve the known-zero diagnosis.
#[test]
fn hidden_singular_matrix_by_symbolic_cancellation_is_detected() {
    let pi_minus_pi = Real::pi() - Real::pi();
    let matrix = Matrix3::new([
        [r(1), r(2), r(3)],
        [r(1) + pi_minus_pi, r(2), r(3)],
        [r(0), r(0), r(1)],
    ]);

    assert_eq!(matrix.determinant().zero_status(), ZeroKnowledge::Zero);
    assert_eq!(matrix.inverse_checked(), Err(Problem::DivideByZero));
}

/// Checks inverse composition and self-division after attempting a determinant's lossy evaluation.
///
/// The rational matrix is fixed. The conversion Result and cache reuse are not
/// asserted, and there is no separate cold-result comparison.
#[test]
fn matrix_division_and_inverse_are_consistent_under_cached_determinant_warming() {
    let matrix = Matrix4::new([
        [frac(11, 10), frac(2, 10), frac(3, 10), frac(4, 10)],
        [frac(5, 10), frac(17, 10), frac(7, 10), frac(-8, 10)],
        [frac(9, 10), frac(-10, 10), frac(23, 10), frac(12, 10)],
        [frac(-13, 10), frac(14, 10), frac(-15, 10), frac(19, 10)],
    ]);
    let warmed_det = matrix.determinant();
    let _ = warmed_det.to_f64_lossy();

    assert_eq!(
        matrix.clone() * matrix.clone().inverse_checked().unwrap(),
        Matrix4::identity()
    );
    assert_eq!(
        matrix.clone().div_matrix_checked(matrix.clone()).unwrap(),
        Matrix4::identity()
    );
}

/// Compares assumed-weight helpers with multiplication on a translated diagonal affine fixture.
///
/// Inputs satisfy w=1 or w=0; the direction result must retain known-zero weight.
/// Check the translated and untranslated coordinates independently.
#[test]
fn homogeneous_transform_helpers_match_direct_multiplication_for_points_and_directions() {
    let transform = Matrix4::new([
        [r(2), r(0), r(0), r(7)],
        [r(0), r(3), r(0), r(-5)],
        [r(0), r(0), r(4), r(11)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let point = Vector4::new([r(13), r(-17), r(19), r(1)]);
    let direction = Vector4::new([r(13), r(-17), r(19), r(0)]);

    assert_eq!(
        transform.transform_vec4_point(&point),
        Vector4::new([r(33), r(-56), r(87), r(1)])
    );
    assert_eq!(
        transform.transform_vec4_direction(&direction),
        Vector4::new([r(26), r(-51), r(76), r(0)])
    );

    assert_eq!(
        transform.transform_vec4_point(&point),
        transform.clone() * point
    );
    assert_eq!(
        transform.transform_vec4_direction(&direction),
        transform.clone() * direction.clone()
    );
    assert_eq!(
        transform.transform_vec4_direction(&direction)[3].zero_status(),
        ZeroKnowledge::Zero
    );
}

/// Requires UnknownZero for an opaque axis norm and exact preservation of the rational unit vector (3/5,4/5,0).
#[test]
fn normalization_checked_rejects_unknown_zero_norm_but_preserves_exact_unit_vectors() {
    let unknown = Vector3::new([unknown_zero(), r(0), r(0)]);
    assert_eq!(unknown.normalize_checked(), Err(Problem::UnknownZero));

    let exact = Vector3::new([frac(3, 5), frac(4, 5), r(0)]);
    assert_eq!(exact.normalize_checked().unwrap(), exact);
}

/// A repeated direction and its negative give the two endpoints of acos.
/// Normalization must still reject an absent or structurally undecided direction.
#[test]
fn symbolic_vector_angle_endpoints_require_valid_directions() {
    let zero = Vector3::zero();
    assert_eq!(zero.angle_to(&zero), Err(Problem::DivideByZero));
    let unknown = Vector3::new([unknown_zero(), r(0), r(0)]);
    assert_eq!(unknown.angle_to(&unknown), Err(Problem::UnknownZero));
    let vector = Vector3::new([r(1), r(1).sin(), r(0)]);
    assert_eq!(vector.angle_to(&vector.clone()), Ok(r(0)));
    assert_eq!(vector.angle_to(&-&vector), Ok(Real::pi()));
}

/// Rational rescaling of a shared symbolic direction preserves or reverses
/// its orientation. Changing just one component can instead produce a right angle.
#[test]
fn symbolic_vector_angles_respect_common_scales_only() {
    let sine = r(1).sin();
    let vector = Vector3::new([r(0), r(1), sine.clone()]);
    for scale in [r(2), frac(3, 7)] {
        let scaled = vector.clone() * scale;
        assert_eq!(vector.angle_to(&scaled), Ok(r(0)));
        assert_eq!(scaled.angle_to(&vector), Ok(r(0)));
        assert_eq!(vector.angle_to(&-&scaled), Ok(Real::pi()));
    }
    let perpendicular = Vector3::new([r(0), -sine, r(1)]);
    assert_eq!(vector.angle_to(&perpendicular), r(0).acos());
}

/// Checks known-zero plane incidence for 36 radical directions through the origin.
///
/// Uses normal (sqrt(2),1,1), offset -1 and direction (sqrt(i),j*sqrt(j),3) for
/// i,j in {1,2,3,5,31,32}. The zero moment and offset −1 leave the
/// direction as the three numerators. Require a positive weight along
/// with exact incidence to exclude the invalid all-zero tuple.
#[test]
fn algebraic_line_plane_intersections_replay_exact_incidence() {
    let sqrt_two = r(2).sqrt().unwrap();
    let plane = ProjectivePlane3::new(Point3::new(sqrt_two, r(1), r(1)), r(-1));

    for i in [1_i32, 2, 3, 5, 31, 32] {
        for j in [1_i32, 2, 3, 5, 31, 32] {
            let direction = Point3::new(r(i).sqrt().unwrap(), r(j) * r(j).sqrt().unwrap(), r(3));
            let line = HomogeneousLine3::new(direction, Point3::new(r(0), r(0), r(0)));
            let intersection = line.intersect_plane(&plane);

            assert_eq!(
                intersection.plane_expression(&plane).zero_status(),
                ZeroKnowledge::Zero
            );
            assert_eq!(intersection.x, line.direction.x);
            assert_eq!(intersection.y, line.direction.y);
            assert_eq!(intersection.z, line.direction.z);
            assert_eq!(
                intersection.w.certified_sign_until(-128).sign(),
                Some(hyperlattice::RealSign::Positive)
            );
        }
    }
}

/// Shared-scale packets have exactly 128 mask bits. The high bit belongs to lane
/// 127, and a 129th coordinate cannot certify the whole point or vector.
#[test]
fn shared_scale_masks_cover_every_coordinate_or_decline() {
    use hyperlattice::{
        PointSharedScaleFacts, PointSharedScaleView, SharedScaleVec, VectorSharedScaleFacts,
        VectorSharedScaleView,
    };
    let zero = Real::zero();
    let one = Real::one();
    let mut input = [&zero; 128];
    input[127] = &one;
    let p = PointSharedScaleView::from_coordinates(input).unwrap();
    let v = VectorSharedScaleView::from_components(input).unwrap();
    let owned = SharedScaleVec::from_components(input.map(Clone::clone)).unwrap();
    assert_eq!(p.known_nonzero_mask, 1 << 127);
    assert_eq!(p.known_zero_mask, u128::MAX >> 1);
    assert_eq!(v.known_nonzero_mask, p.known_nonzero_mask);
    assert_eq!(owned.facts(), v.facts());
    assert_eq!(owned.squared_norm(), one);

    for (value, all_zero) in [(&zero, true), (&one, false)] {
        let p = PointSharedScaleView::from_coordinates([value; 128]).unwrap();
        let v = VectorSharedScaleView::from_components([value; 128]).unwrap();
        assert_eq!(p.is_known_zero(), all_zero);
        assert_eq!(p.is_known_dense(), !all_zero);
        assert_eq!(v.is_known_zero(), all_zero);
        assert_eq!(v.is_known_dense(), !all_zero);
    }

    assert!(PointSharedScaleView::from_coordinates([&one; 129]).is_none());
    assert!(VectorSharedScaleView::from_components([&one; 129]).is_none());
    assert!(SharedScaleVec::from_components([&one; 129].map(Clone::clone)).is_none());

    for mask in [0, 1, u128::MAX] {
        let point = PointSharedScaleFacts::<129> {
            exact: p.exact,
            known_zero_mask: mask,
            known_nonzero_mask: mask,
            unknown_zero_mask: 0,
        };
        let vector = VectorSharedScaleFacts::<129> {
            exact: v.exact,
            known_zero_mask: mask,
            known_nonzero_mask: mask,
            unknown_zero_mask: 0,
        };
        assert!(!point.is_known_zero() && !point.is_known_dense());
        assert!(!vector.is_known_zero() && !vector.is_known_dense());
    }
}

/// Oversized packet requests record each public entry once and perform no
/// traced scalar queries. Construct the exact inputs before enabling tracing.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn oversized_masks_decline_before_scalar_dispatch() {
    use hyperlattice::{PointSharedScaleView, SharedScaleVec, VectorSharedScaleView};
    use hyperreal::dispatch_trace;

    let one = Real::one();
    let owned = [&one; 129].map(Clone::clone);
    dispatch_trace::reset();
    dispatch_trace::with_recording(|| {
        assert!(PointSharedScaleView::from_coordinates([&one; 129]).is_none());
        assert!(VectorSharedScaleView::from_components([&one; 129]).is_none());
        assert!(SharedScaleVec::from_components(owned).is_none());
    });
    let counts = dispatch_trace::take();
    let actual: Vec<_> = counts.iter().map(|c| (c.path, c.count)).collect();
    assert_eq!(
        actual,
        [
            ("point-shared-scale-view-from-coordinates", 1),
            ("shared-scale-vec-from-components", 1),
            ("shared-scale-view-from-components", 1),
        ]
    );
}
