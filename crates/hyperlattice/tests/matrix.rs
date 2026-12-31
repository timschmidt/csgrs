//! Matrix arithmetic, structural facts and homogeneous-transform regression fixtures.
//!
//! Exact rational expectations cover selected determinants, inverses, coordinate
//! transforms and metadata. Other checks compare related implementation paths or
//! compose a computed inverse with its source; those are not independent oracles.
//! The sampled-helix alignment helper instead checks lossy binary64 values with
//! absolute tolerance 1e-12, after adopting sampled coordinates as exact inputs.
//!
//! Unknown cheap zero knowledge is distinct from mathematical singularity. The
//! integer singular fixtures require DivideByZero. Checked inversion of the
//! unresolved sine difference requires UnknownZero.
//! Triangular shape tests cover cancellation and retry during exact reduction
//! and trace the order of guards. They establish no cancellation latency,
//! general symbolic equality or performance bound. Advisory schedule labels
//! describe structural facts and can differ from execution traces.

/// Shared exact scalar, unknown-status, and cancellation fixtures for these matrix tests.
mod common;

use common::{abort_signal, frac, r, unknown_zero};
use hyperlattice::{
    Matrix3, Matrix3TransformKind, Matrix4, Matrix4TransformKind, MatrixDeterminantScheduleHint,
    Point3, Problem, Real, RealSign, SignedAxis4, SignedPermutation4, SymbolicDependencyMask,
    UnitVector3, Vector3, Vector4, ZeroKnowledge,
};

/// Checks determinant one, inverse/product composition and zero/one power identities.
///
/// The inverse is verified through multiplication by its source, not literal entries.
#[test]
fn matrix3_inverse_and_power() {
    let matrix = Matrix3::new([[r(1), r(2), r(3)], [r(0), r(1), r(4)], [r(5), r(6), r(0)]]);

    assert_eq!(matrix.determinant(), r(1));
    assert_eq!(
        matrix.clone() * matrix.clone().inverse().unwrap(),
        Matrix3::identity()
    );
    assert_eq!((matrix.clone() ^ 0).unwrap(), Matrix3::identity());
    assert_eq!((matrix.clone() ^ 1).unwrap(), matrix);
}

/// Checks scaled positive/negative Y axes retain the corresponding named rotation expression.
#[test]
fn axis_angle_coordinate_axes_retain_named_rotation_structure() {
    let angle = frac(1, 10_000).to_radians();

    assert_eq!(
        Matrix4::rotation_axis_angle(&Vector3::new([r(0), r(7), r(0)]), angle.clone()).unwrap(),
        Matrix4::rotation_y(angle.clone())
    );
    assert_eq!(
        Matrix4::rotation_axis_angle(&Vector3::new([r(0), r(-3), r(0)]), angle.clone()).unwrap(),
        Matrix4::rotation_y(-angle)
    );
}

/// Converts a finite binary64 fixture coordinate to its exact binary rational value.
///
/// Panics on nonfinite input; this helper does not recover an intended decimal
/// or an analytic value from a previously rounded float.
fn dyadic(value: f64) -> Real {
    Real::try_from(value).unwrap()
}

/// Unit chord and normalized chord bisector at the start of the sampled helix
/// swept by csgrs's `extrude` example. Binary64 sine/cosine samples are adopted
/// as exact binary values before chord normalization; these are not analytic
/// helix derivatives. Both resulting vectors are unit vectors, but the fixture's
/// cross product lacks the cheap nonzero certificate checked by the test.
fn sampled_helix_tangents() -> (UnitVector3, UnitVector3) {
    // Adopt one sampled helix position as three exact binary rational coordinates.
    let point = |index: u32| {
        let t = f64::from(index) * 0.15;
        Vector3::new([
            dyadic(t.cos() * 0.6),
            dyadic(t.sin() * 0.6),
            dyadic(f64::from(index) * 0.04),
        ])
    };
    let incoming = UnitVector3::from_direction(&(point(1) - point(0))).unwrap();
    let outgoing = UnitVector3::from_direction(&(point(2) - point(1))).unwrap();
    let bisector =
        UnitVector3::from_direction(&(incoming.as_vector() + outgoing.as_vector())).unwrap();
    (incoming, bisector)
}

/// Checks vector alignment and linear-block orthogonality after lossy binary64 conversion.
///
/// Uses absolute tolerance 1e-12 for these fixtures. This is numerical consistency
/// evidence, not an exact equality, source-fidelity or universal topology proof.
fn assert_numerically_maps(rotation: &Matrix4, from: &Vector3, to: &Vector3) {
    // Binary64 consistency checks for direction mapping and orthogonality;
    // the tolerance is not an exact matrix or equality certificate.
    let mapped = rotation.transform_direction3(from);
    for axis in 0..3 {
        let error =
            (mapped.0[axis].to_f64_lossy().unwrap() - to.0[axis].to_f64_lossy().unwrap()).abs();
        assert!(error < 1.0e-12, "axis {axis} error {error}");
    }
    for row in 0..3 {
        for column in 0..3 {
            let dot = (0..3)
                .map(|k| {
                    rotation[k][row].to_f64_lossy().unwrap()
                        * rotation[k][column].to_f64_lossy().unwrap()
                })
                .sum::<f64>();
            let expected = if row == column { 1.0 } else { 0.0 };
            assert!((dot - expected).abs() < 1.0e-12);
        }
    }
}

/// Exercises algebraic alignment when a sampled-frame cross axis lacks a cheap nonzero proof.
///
/// Checks the unknown unit-cross result, then numerical forward/backward alignment
/// through the shared tolerance helper. The assertions do not establish exact
/// structural equality of the generated matrices.
#[test]
fn rotation_between_vectors_does_not_require_a_structural_axis_certificate() {
    let (start, end) = sampled_helix_tangents();
    let (from, to) = (start.as_vector(), end.as_vector());
    // The structural axis normalization alone cannot certify this nonzero
    // cross product; it is not evidence that the vectors are parallel.
    assert_eq!(from.unit_cross_checked(to), Err(Problem::UnknownZero));

    let rotation = Matrix4::rotation_between_vectors(from, to).unwrap();
    assert_numerically_maps(&rotation, from, to);
    let unit = Matrix4::rotation_between_unit_vectors(&start, &end).unwrap();
    assert_numerically_maps(&unit, from, to);
    let back = Matrix4::rotation_between_unit_vectors(&end, &start).unwrap();
    assert_numerically_maps(&back, to, from);
}

/// Checks exact rational alignment, identity and selected antipodal failures on unit fixtures.
///
/// Compares the two entry points and literal mapped vectors, preserving rational
/// representation facts. Opposite Z and Pythagorean directions must return
/// DivideByZero through the unit entry point, which has no half-turn selector.
#[test]
fn rotation_between_unit_vectors_keeps_structural_forms_and_typed_antipodes() {
    let pythagorean = Vector3::new([frac(3, 5), r(0), frac(4, 5)]);
    for (from, to) in [
        (Vector3::x(), Vector3::y()),
        (Vector3::z(), pythagorean.clone()),
        (pythagorean.clone(), Vector3::x()),
    ] {
        let start = UnitVector3::from_direction(&from).unwrap();
        let end = UnitVector3::from_direction(&to).unwrap();
        assert_eq!(start.as_vector(), &from);
        assert_eq!(end.as_vector(), &to);
        let unit = Matrix4::rotation_between_unit_vectors(&start, &end).unwrap();
        // Already-unit inputs reach the same retained representation.
        assert_eq!(unit, Matrix4::rotation_between_vectors(&from, &to).unwrap());
        assert_eq!(unit.transform_direction3(&from), to);
        assert!(unit.exact_facts().is_nonempty_exact_rational());
    }
    assert_eq!(
        Matrix4::rotation_between_unit_vectors(&UnitVector3::y(), &UnitVector3::y()).unwrap(),
        Matrix4::identity()
    );
    // The unit form has no implicit half-turn axis policy: an antipodal pair
    // is a typed failure, never an arbitrary rotation.
    assert_eq!(
        Matrix4::rotation_between_unit_vectors(
            &UnitVector3::z(),
            &UnitVector3::from_direction(&-Vector3::z()).unwrap()
        ),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        Matrix4::rotation_between_unit_vectors(
            &UnitVector3::from_direction(&pythagorean).unwrap(),
            &UnitVector3::from_direction(&-pythagorean).unwrap()
        ),
        Err(Problem::DivideByZero)
    );
}

/// A raw dot of one can hide a turn. In the XZ plane, the target
/// (1, 0, 3/4) has length 5/4, so the unique minimal turn fixes Y
/// and has cosine 4/5. Editing the source cannot alter the unit proof.
#[test]
fn unit_alignment_needs_normalized_dot_and_independent_coordinates() {
    let mut target = Vector3::new([r(1), r(0), frac(3, 4)]);
    assert_eq!(Vector3::x().dot(&target), r(1));
    let unit = UnitVector3::from_direction(&target).unwrap();
    target[2] = r(0);
    assert_eq!(target, Vector3::x());
    assert_eq!(
        unit.as_vector(),
        &Vector3::new([frac(4, 5), r(0), frac(3, 5)])
    );
    let rotation = Matrix4::rotation_between_unit_vectors(&UnitVector3::x(), &unit).unwrap();
    assert_eq!(
        rotation,
        Matrix4::new([
            [frac(4, 5), r(0), frac(-3, 5), r(0)],
            [r(0), r(1), r(0), r(0)],
            [frac(3, 5), r(0), frac(4, 5), r(0)],
            [r(0), r(0), r(0), r(1)],
        ])
    );
    let reverse = Matrix4::rotation_between_unit_vectors(&unit, &UnitVector3::x()).unwrap();
    assert_eq!(reverse * rotation, Matrix4::identity());
}

/// Parallel chords of lengths two and three used to produce six times
/// the identity. A zero direction used to collapse the whole linear block.
/// Only the general rotation chooses an axis at a half turn.
#[test]
fn unit_alignment_separates_parallel_zero_and_opposite_chords() {
    let a = Vector3::x() * r(2);
    let b = Vector3::x() * r(3);
    let start = UnitVector3::from_direction(&a).unwrap();
    let end = UnitVector3::from_direction(&b).unwrap();
    assert_eq!(
        Matrix4::rotation_between_unit_vectors(&start, &end),
        Ok(Matrix4::identity())
    );
    assert_eq!(
        UnitVector3::from_direction(&Vector3::zero()),
        Err(Problem::DivideByZero)
    );
    let opposite = -b;
    let antipode = UnitVector3::from_direction(&opposite).unwrap();
    assert_eq!(
        Matrix4::rotation_between_unit_vectors(&start, &antipode),
        Err(Problem::DivideByZero)
    );
    let selected = Matrix4::rotation_between_vectors(&a, &opposite).unwrap();
    assert_eq!(selected.transform_direction3(&a), -a);
    assert_eq!(selected.transform_direction3(&Vector3::z()), Vector3::z());
}

/// The same-direction shortcut reuses the proof without another norm.
/// A sampled bisector still reaches the algebraic fallback exactly once.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn unit_transport_dispatch_reuses_normalization() {
    use hyperreal::dispatch_trace as trace;
    let axis = UnitVector3::x();
    trace::reset();
    let identity = trace::with_recording(|| Matrix4::rotation_between_unit_vectors(&axis, &axis));
    let counts = trace::take_trace();
    assert_eq!(identity, Ok(Matrix4::identity()));
    assert_eq!(
        counts.path_count("hyperlattice_vector", "method", "dot3"),
        1
    );
    assert_eq!(counts.layer_count("hyperlattice_vector"), 1);
    assert_eq!(
        counts.path_count("hyperlattice_matrix", "constructor", "identity"),
        1
    );
    assert_eq!(
        counts.path_count(
            "hyperlattice_matrix",
            "constructor",
            "rotation-between-unit-vectors"
        ),
        1
    );
    assert_eq!(counts.layer_count("hyperlattice_matrix"), 2);

    let (from, to) = sampled_helix_tangents();
    trace::reset();
    let rotation = trace::with_recording(|| Matrix4::rotation_between_unit_vectors(&from, &to));
    let counts = trace::take_trace();
    assert_eq!(
        counts.path_count(
            "hyperlattice_matrix",
            "rotation-between-unit-vectors",
            "algebraic-rodrigues"
        ),
        1
    );
    assert_numerically_maps(&rotation.unwrap(), from.as_vector(), to.as_vector());
}

/// Checks all-entry exact facts on common thirds and the 4×4 identity.
///
/// The identity is both dyadic and shared-denominator; the thirds fixture is
/// shared-denominator without being dyadic.
#[test]
fn matrix_exact_facts_expose_dyadic_and_shared_denominator_schedules() {
    let thirds = Matrix3::new([
        [frac(1, 3), frac(2, 3), frac(4, 3)],
        [frac(5, 3), frac(7, 3), frac(8, 3)],
        [frac(10, 3), frac(11, 3), frac(13, 3)],
    ]);
    let third_facts = thirds.exact_facts();
    assert_eq!(third_facts.len, 9);
    assert!(third_facts.is_nonempty_exact_rational());
    assert!(!third_facts.has_dyadic_schedule());
    assert!(third_facts.has_shared_denominator_schedule());

    let identity_facts = Matrix4::identity().exact_facts();
    assert_eq!(identity_facts.len, 16);
    assert!(identity_facts.has_dyadic_schedule());
    assert!(identity_facts.has_shared_denominator_schedule());
}

/// Checks exact mask layouts and shape flags for both identities and a translation.
///
/// Assertions distinguish entry facts, sparse support, absent zero-lane proofs,
/// out-of-range indices, and translation-column effects on homogeneous structure.
#[test]
fn matrix_structural_facts_expose_sparse_masks_and_shape_flags() {
    let identity3 = Matrix3::identity();
    let identity3_facts = identity3.structural_facts();
    assert!(identity3_facts.is_identity);
    assert!(identity3_facts.is_diagonal);
    assert!(identity3_facts.is_exact_rational_uniform_scale);
    assert!(identity3_facts.is_upper_triangular);
    assert!(identity3_facts.is_lower_triangular);
    assert_eq!(
        identity3_facts.transform_kind,
        Matrix3TransformKind::Identity
    );
    assert!(!identity3_facts.is_zero());
    assert_eq!(identity3_facts.zero_mask, 238);
    assert_eq!(identity3_facts.one_mask, 273);
    assert_eq!(identity3_facts.row_zero_masks, [0b110, 0b101, 0b011]);
    assert_eq!(identity3_facts.column_zero_masks, [0b110, 0b101, 0b011]);
    assert_eq!(identity3_facts.entry_known_zero(0, 1), Some(true));
    assert_eq!(identity3_facts.entry_known_zero(0, 0), Some(false));
    assert_eq!(identity3_facts.entry_known_one(0, 0), Some(true));
    assert_eq!(identity3_facts.entry_known_one(0, 1), Some(false));
    assert_eq!(identity3_facts.row_zero_mask(1), Some(0b101));
    assert_eq!(identity3_facts.row_known_zero_count(1), Some(2));
    assert_eq!(identity3_facts.column_known_zero_count(0), Some(2));
    assert_eq!(identity3_facts.row_is_known_zero(1), Some(false));
    assert_eq!(identity3_facts.column_is_known_zero(0), Some(false));
    assert!(!identity3_facts.has_known_zero_row());
    assert!(!identity3_facts.has_known_zero_column());
    assert!(!identity3_facts.has_known_zero_lane());
    assert_eq!(identity3_facts.row_has_sparse_support(1), Some(true));
    assert_eq!(identity3_facts.column_has_sparse_support(0), Some(true));
    assert!(identity3_facts.all_rows_have_sparse_support());
    assert!(identity3_facts.all_columns_have_sparse_support());
    assert_eq!(identity3_facts.column_zero_mask(3), None);
    assert_eq!(identity3_facts.entry_known_zero(3, 0), None);
    assert!(identity3_facts.exact.has_dyadic_schedule());
    assert!(identity3_facts.symbolic_dependencies.is_empty());

    let identity4 = Matrix4::identity();
    let identity4_facts = identity4.structural_facts();
    assert!(identity4_facts.is_identity);
    assert!(identity4_facts.is_exact_rational_uniform_scale);
    assert!(identity4_facts.is_affine);
    assert!(identity4_facts.is_affine_translation);
    assert!(identity4_facts.linear_is_diagonal);
    assert!(identity4_facts.direction_linear_is_diagonal);
    assert_eq!(
        identity4_facts.transform_kind,
        Matrix4TransformKind::Identity
    );
    assert_eq!(identity4_facts.zero_mask, 31_710);
    assert_eq!(identity4_facts.one_mask, 33_825);
    assert_eq!(
        identity4_facts.row_zero_masks,
        [0b1110, 0b1101, 0b1011, 0b0111]
    );
    assert_eq!(
        identity4_facts.column_zero_masks,
        [0b1110, 0b1101, 0b1011, 0b0111]
    );
    assert_eq!(identity4_facts.translation_xyz_zero, [true, true, true]);
    assert_eq!(identity4_facts.entry_known_zero(3, 0), Some(true));
    assert_eq!(identity4_facts.entry_known_one(3, 3), Some(true));
    assert_eq!(identity4_facts.row_known_zero_count(3), Some(3));
    assert_eq!(identity4_facts.column_known_zero_count(3), Some(3));
    assert_eq!(identity4_facts.row_is_known_zero(3), Some(false));
    assert_eq!(identity4_facts.column_is_known_zero(3), Some(false));
    assert!(!identity4_facts.has_known_zero_row());
    assert!(!identity4_facts.has_known_zero_column());
    assert!(!identity4_facts.has_known_zero_lane());
    assert_eq!(identity4_facts.row_has_sparse_support(3), Some(true));
    assert_eq!(identity4_facts.column_has_sparse_support(3), Some(true));
    assert!(identity4_facts.all_rows_have_sparse_support());
    assert!(identity4_facts.all_columns_have_sparse_support());
    assert_eq!(
        identity4_facts
            .signed_permutation
            .map(SignedPermutation4::rows),
        Some([
            SignedAxis4::PosX,
            SignedAxis4::PosY,
            SignedAxis4::PosZ,
            SignedAxis4::PosW,
        ])
    );
    assert_eq!(
        Matrix4::signed_permutation_inverse(identity4_facts.signed_permutation.unwrap()),
        Matrix4::identity()
    );
    assert!(identity4_facts.symbolic_dependencies.is_empty());

    let translation = Matrix4::affine_translation([r(2), r(0), r(-3)]);
    let translation_facts = translation.structural_facts();
    assert!(translation_facts.is_affine);
    assert!(translation_facts.is_affine_translation);
    assert_eq!(
        translation_facts.transform_kind,
        Matrix4TransformKind::AffineTranslation
    );
    assert_eq!(translation_facts.translation_xyz_zero, [false, true, false]);
    assert_eq!(translation_facts.row_zero_mask(0), Some(0b0110));
    assert_eq!(translation_facts.row_known_zero_count(0), Some(2));
    assert_eq!(translation_facts.row_has_sparse_support(0), Some(false));
    assert_eq!(translation_facts.column_zero_mask(1), Some(0b1101));
    assert_eq!(translation_facts.column_has_sparse_support(1), Some(true));
    assert!(!translation_facts.all_rows_have_sparse_support());
    assert!(!translation_facts.all_columns_have_sparse_support());
    assert_eq!(translation_facts.signed_permutation, None);
    assert_ne!(
        translation_facts.transform_kind,
        Matrix4TransformKind::SignedPermutation
    );
}

/// Checks the dispatch labels for projective, affine, diagonal-affine, and signed
/// permutation fixtures. These examples test classification, not arbitrary-map
/// invertibility or topological validity.
#[test]
fn matrix_structural_facts_select_recognized_transform_shapes() {
    let projective3 = Matrix3::new([[r(1), r(0), r(0)], [r(0), r(1), r(0)], [r(1), r(0), r(1)]]);
    assert_eq!(
        projective3.structural_facts().transform_kind,
        Matrix3TransformKind::General
    );

    let affine3 = Matrix3::new([
        [r(2), r(1), r(3)],
        [r(4), r(5), r(6)],
        [Real::zero(), Real::zero(), r(1)],
    ]);
    assert_eq!(
        affine3.structural_facts().transform_kind,
        Matrix3TransformKind::Affine
    );

    let diagonal_affine4 = Matrix4::diagonal([r(2), r(3), r(5), r(1)]);
    assert_eq!(
        diagonal_affine4.structural_facts().transform_kind,
        Matrix4TransformKind::AffineDiagonalLinear
    );

    let signed = Matrix4::from_signed_rows([
        SignedAxis4::PosY,
        SignedAxis4::NegX,
        SignedAxis4::PosW,
        SignedAxis4::NegZ,
    ]);
    assert_eq!(
        signed.structural_facts().transform_kind,
        Matrix4TransformKind::SignedPermutation
    );

    let projective4 = Matrix4::new([
        [r(1), Real::zero(), Real::zero(), Real::zero()],
        [Real::zero(), r(1), Real::zero(), Real::zero()],
        [Real::zero(), Real::zero(), r(1), Real::zero()],
        [r(1), Real::zero(), Real::zero(), r(1)],
    ]);
    assert_eq!(
        projective4.structural_facts().transform_kind,
        Matrix4TransformKind::General
    );
}

/// A general classification can describe an identity after normalization,
/// a map with no finite image, or an exact identity with an unproved zero.
/// The tag alone cannot decide invertibility or point validity.
#[test]
fn general_transform_kind_leaves_geometric_questions_open() {
    let point = Point3::new(r(1), r(2), r(3));
    for scale in [2, -2, 0] {
        let a = Matrix3::uniform_scale(r(scale));
        let b = Matrix4::uniform_scale(r(scale));
        assert_eq!(
            a.structural_facts().transform_kind,
            Matrix3TransformKind::General
        );
        assert_eq!(
            b.structural_facts().transform_kind,
            Matrix4TransformKind::General
        );
        assert_eq!(a.determinant(), r(scale.pow(3)));
        assert_eq!(b.determinant(), r(scale.pow(4)));
        if scale == 0 {
            assert_eq!(b.transform_point3(&point), Err(Problem::DivideByZero));
        } else {
            assert_eq!(b.transform_point3(&point).unwrap(), point);
        }
    }

    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero = &sine * &sine + &cosine * &cosine - Real::one();
    assert_eq!(zero.zero_status(), ZeroKnowledge::Unknown);
    let mut a = Matrix3::identity();
    let mut b = Matrix4::identity();
    a[2][0] = zero.clone();
    b[3][0] = zero.clone();
    let old_a = a.structural_facts();
    let old_b = b.structural_facts();
    assert_eq!(old_a.transform_kind, Matrix3TransformKind::General);
    assert_eq!(old_b.transform_kind, Matrix4TransformKind::General);
    assert!(zero.exact_rational_normal_form().unwrap().is_zero());
    a[2][0] = r(0);
    b[3][0] = r(0);
    assert_eq!(
        a.structural_facts().transform_kind,
        Matrix3TransformKind::Identity
    );
    assert_eq!(
        b.structural_facts().transform_kind,
        Matrix4TransformKind::Identity
    );
    assert_eq!(old_a.entry_known_zero(2, 0), Some(false));
    assert_eq!(old_b.entry_known_zero(3, 0), Some(false));
}

/// Checks a zero row in 3D matrix storage and a zero column in 4D storage.
///
/// The expected masks imply a zero determinant; opposite lane queries and invalid
/// indices distinguish absent certificates from out-of-range access.
#[test]
fn matrix_structural_facts_expose_zero_lane_certificates() {
    let zero_row = Matrix3::new([
        [r(1), r(2), r(3)],
        [Real::zero(), Real::zero(), Real::zero()],
        [r(4), r(5), r(6)],
    ]);
    let row_facts = zero_row.structural_facts();
    assert_eq!(row_facts.row_is_known_zero(1), Some(true));
    assert_eq!(row_facts.row_is_known_zero(3), None);
    assert_eq!(row_facts.column_is_known_zero(1), Some(false));
    assert!(row_facts.has_known_zero_row());
    assert!(!row_facts.has_known_zero_column());
    assert!(row_facts.has_known_zero_lane());
    assert_eq!(
        row_facts.determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::StructurallyZero
    );

    let zero_column = Matrix4::new([
        [r(1), Real::zero(), r(2), r(3)],
        [r(4), Real::zero(), r(5), r(6)],
        [r(7), Real::zero(), r(8), r(9)],
        [r(10), Real::zero(), r(11), r(12)],
    ]);
    let column_facts = zero_column.structural_facts();
    assert_eq!(column_facts.column_is_known_zero(1), Some(true));
    assert_eq!(column_facts.column_is_known_zero(4), None);
    assert_eq!(column_facts.row_is_known_zero(0), Some(false));
    assert!(!column_facts.has_known_zero_row());
    assert!(column_facts.has_known_zero_column());
    assert!(column_facts.has_known_zero_lane());
    assert_eq!(
        column_facts.determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::StructurallyZero
    );
}

/// Checks rational uniform scales, unequal rational diagonals, and a symbolic scale.
///
/// The equal π diagonals remain unrecognized by the rational-only uniform-scale
/// flag, while diagonal shape is still retained.
#[test]
fn matrix_structural_facts_certify_exact_rational_uniform_scale_conservatively() {
    let matrix3 = Matrix3::uniform_scale(frac(3, 5));
    let facts3 = matrix3.structural_facts();
    assert!(facts3.is_diagonal);
    assert!(facts3.is_exact_rational_uniform_scale);

    let matrix4 = Matrix4::uniform_scale(frac(-7, 9));
    let facts4 = matrix4.structural_facts();
    assert!(facts4.is_diagonal);
    assert!(facts4.is_exact_rational_uniform_scale);

    let non_uniform = Matrix4::diagonal([frac(2, 3), frac(2, 3), frac(5, 3), frac(2, 3)]);
    let non_uniform_facts = non_uniform.structural_facts();
    assert!(non_uniform_facts.is_diagonal);
    assert!(!non_uniform_facts.is_exact_rational_uniform_scale);

    let symbolic_uniform = Matrix4::uniform_scale(Real::pi());
    let symbolic_facts = symbolic_uniform.structural_facts();
    assert!(symbolic_facts.is_diagonal);
    assert!(!symbolic_facts.is_exact_rational_uniform_scale);
}

/// Checks retained signed-axis rows and sparse scheduling for a signed permutation.
///
/// A second fixture repeats a unit column and must not receive that certificate.
#[test]
fn matrix4_structural_facts_certify_signed_permutation_rows() {
    let rows = [
        SignedAxis4::PosY,
        SignedAxis4::NegX,
        SignedAxis4::PosW,
        SignedAxis4::NegZ,
    ];
    let matrix = Matrix4::from_signed_rows(rows);
    let facts = matrix.structural_facts();

    assert_eq!(
        facts.signed_permutation.map(SignedPermutation4::rows),
        Some(rows)
    );
    assert_eq!(
        facts.signed_permutation,
        Some(SignedPermutation4::new(rows).unwrap())
    );
    assert!(facts.all_rows_have_sparse_support());
    assert!(facts.all_columns_have_sparse_support());
    assert_eq!(
        facts.determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::SparseSupport
    );

    let duplicate_column = Matrix4::new([
        [r(1), Real::zero(), Real::zero(), Real::zero()],
        [r(-1), Real::zero(), Real::zero(), Real::zero()],
        [Real::zero(), Real::zero(), r(1), Real::zero()],
        [Real::zero(), Real::zero(), Real::zero(), r(1)],
    ]);
    let duplicate_facts = duplicate_column.structural_facts();
    assert_eq!(duplicate_facts.signed_permutation, None);
    assert_ne!(
        duplicate_facts.transform_kind,
        Matrix4TransformKind::SignedPermutation
    );
}

/// Checks dependency-family unions for diagonal matrices containing π, log, trig,
/// and exponential constants; the first fixture also excludes a trig dependency.
#[test]
fn matrix_structural_facts_summarize_symbolic_dependencies() {
    let matrix3 = Matrix3::new([
        [Real::pi(), Real::zero(), Real::zero()],
        [Real::zero(), r(2).ln().unwrap(), Real::zero()],
        [Real::zero(), Real::zero(), r(1)],
    ]);
    let facts3 = matrix3.structural_facts();
    assert!(
        facts3
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
    assert!(
        facts3
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::LOG)
    );
    assert!(
        !facts3
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::TRIG)
    );

    let trig = (frac(1, 5) * Real::pi()).sin();
    let matrix4 = Matrix4::new([
        [trig, Real::zero(), Real::zero(), Real::zero()],
        [Real::zero(), Real::e(), Real::zero(), Real::zero()],
        [Real::zero(), Real::zero(), r(1), Real::zero()],
        [Real::zero(), Real::zero(), Real::zero(), r(1)],
    ]);
    let facts4 = matrix4.structural_facts();
    assert!(
        facts4
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::TRIG)
    );
    assert!(
        facts4
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
    assert!(
        facts4
            .symbolic_dependencies
            .contains(SymbolicDependencyMask::EXP)
    );
}

/// Exercises all eight determinant hint variants with explicit matrix fixtures.
///
/// Assertions check shape-driven, rational-driven, and fallback classification;
/// these schedule checks do not compare determinant implementations.
#[test]
fn matrix_structural_facts_select_advisory_determinant_schedules() {
    let zero_row = Matrix3::new([
        [r(1), r(2), r(3)],
        [Real::zero(), Real::zero(), Real::zero()],
        [r(4), r(5), r(6)],
    ]);
    assert_eq!(
        zero_row.structural_facts().determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::StructurallyZero
    );
    assert!(
        zero_row
            .structural_facts()
            .determinant_schedule_hint()
            .is_shape_driven()
    );

    let diagonal = Matrix3::diagonal([r(2), r(3), r(5)]);
    assert_eq!(
        diagonal.structural_facts().determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::Diagonal
    );

    let triangular = Matrix3::new([
        [r(2), r(1), r(4)],
        [Real::zero(), r(3), r(5)],
        [Real::zero(), Real::zero(), r(7)],
    ]);
    assert_eq!(
        triangular.structural_facts().determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::Triangular
    );

    let sparse_permutation = Matrix4::new([
        [Real::zero(), r(2), Real::zero(), Real::zero()],
        [r(3), Real::zero(), Real::zero(), Real::zero()],
        [Real::zero(), Real::zero(), Real::zero(), r(5)],
        [Real::zero(), Real::zero(), r(7), Real::zero()],
    ]);
    assert_eq!(
        sparse_permutation
            .structural_facts()
            .determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::SparseSupport
    );

    let shared = Matrix3::new([
        [frac(1, 5), frac(2, 5), frac(3, 5)],
        [frac(4, 5), frac(6, 5), frac(7, 5)],
        [frac(8, 5), frac(9, 5), frac(11, 5)],
    ]);
    assert_eq!(
        shared.structural_facts().determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::SharedDenominator
    );
    assert!(
        shared
            .structural_facts()
            .determinant_schedule_hint()
            .is_exact_rational_driven()
    );

    let dyadic = Matrix3::new([
        [frac(1, 2), frac(1, 4), frac(3, 8)],
        [frac(5, 16), frac(7, 32), frac(9, 64)],
        [frac(11, 128), frac(13, 256), frac(15, 512)],
    ]);
    assert_eq!(
        dyadic.structural_facts().determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::Dyadic
    );

    let exact = Matrix3::new([
        [frac(1, 3), frac(2, 5), frac(3, 7)],
        [frac(4, 11), frac(5, 13), frac(6, 17)],
        [frac(7, 19), frac(8, 23), frac(9, 29)],
    ]);
    assert_eq!(
        exact.structural_facts().determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::ExactRational
    );

    let symbolic = Matrix3::new([
        [Real::pi(), frac(2, 5), frac(3, 7)],
        [frac(4, 11), frac(5, 13), frac(6, 17)],
        [frac(7, 19), frac(8, 23), frac(9, 29)],
    ]);
    assert_eq!(
        symbolic.structural_facts().determinant_schedule_hint(),
        MatrixDeterminantScheduleHint::GenericRealFallback
    );
    assert!(
        symbolic
            .structural_facts()
            .determinant_schedule_hint()
            .requires_generic_real_fallback()
    );
}

/// Checks the inverse-first negative-square result against two copies of the inverse.
///
/// This is a composition check on a rational fixture, not an independent inverse oracle.
#[test]
fn matrix3_negative_power_matches_repeated_inverse_product() {
    let matrix = Matrix3::new([[r(2), r(1), r(0)], [r(0), r(3), r(1)], [r(1), r(0), r(2)]]);
    let inverse = matrix.clone().inverse().unwrap();

    assert_eq!(matrix.powi(-2).unwrap(), inverse.clone() * inverse);
}

/// Checks that 4×4 identity multiplication preserves a concrete homogeneous vector.
#[test]
fn matrix4_identity_and_vector_multiply() {
    let vector = Vector4::new([r(1), r(2), r(3), r(4)]);
    assert_eq!(Matrix4::identity() * vector.clone(), vector);
}

/// Checks exact independent point/direction results under diagonal scaling and translation.
///
/// Ordinary multiplication, named transforms, and homogeneous batches must agree;
/// directions omit translation while points include it.
#[test]
fn matrix4_translated_diagonal_affine_preserves_point_direction_semantics() {
    let transform = Matrix4::new([
        [r(2), r(0), r(0), r(100)],
        [r(0), r(3), r(0), r(200)],
        [r(0), r(0), r(4), r(300)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let direction = Vector4::new([r(5), r(7), r(11), r(0)]);
    let point = Vector4::new([r(5), r(7), r(11), r(1)]);

    let transformed_direction = Vector4::new([r(10), r(21), r(44), r(0)]);
    let transformed_point = Vector4::new([r(110), r(221), r(344), r(1)]);

    assert_eq!(transform.clone() * direction.clone(), transformed_direction);
    assert_eq!(
        transform.clone().transform_vec4_direction(&direction),
        transformed_direction
    );
    assert_eq!(transform.clone() * point.clone(), transformed_point);
    assert_eq!(transform.transform_vec4_point(&point), transformed_point);

    assert_eq!(
        transform
            .transform_vec4_batch(&[direction.clone(), Vector4::new([r(13), r(17), r(19), r(0)])])
            .unwrap(),
        vec![
            transformed_direction.clone(),
            Vector4::new([r(26), r(51), r(76), r(0)]),
        ]
    );
    assert_eq!(
        transform
            .transform_vec4_batch(&[point.clone(), Vector4::new([r(13), r(17), r(19), r(1)])])
            .unwrap(),
        vec![
            transformed_point.clone(),
            Vector4::new([r(126), r(251), r(376), r(1)]),
        ]
    );
}

/// Checks the full homogeneous contribution of weight minus one.
///
/// Independent integer expectations distinguish it from weights zero and one,
/// including a mixed batch containing both negative-weight and ordinary points.
/// These assertions check values, not which internal dispatch path was selected.
#[test]
fn matrix4_negative_weight_subtracts_the_translation_column() {
    let transform = Matrix4::new([
        [r(2), r(0), r(0), r(100)],
        [r(0), r(3), r(0), r(200)],
        [r(0), r(0), r(4), r(300)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let negative_weight = Vector4::new([r(5), r(7), r(11), -r(1)]);
    let point = Vector4::new([r(5), r(7), r(11), r(1)]);

    // Weight -1 contributes the negative translation column, unlike weights
    // zero and one. The expected coordinates check that contribution without
    // counting or prescribing the implementation's dispatch steps.
    let expected_negative = Vector4::new([r(-90), r(-179), r(-256), -r(1)]);
    assert_eq!(
        transform.clone() * negative_weight.clone(),
        expected_negative
    );
    assert_eq!(
        transform
            .transform_vec4_batch(std::slice::from_ref(&negative_weight))
            .unwrap(),
        vec![expected_negative.clone()]
    );

    assert_eq!(
        transform
            .transform_vec4_batch(&[negative_weight.clone(), point.clone()])
            .unwrap(),
        vec![
            expected_negative,
            Vector4::new([r(110), r(221), r(344), r(1)])
        ]
    );
}

/// Compares assumed point/direction batches with single-vector wrappers, including identity.
///
/// Inputs satisfy the assumed weights; wrapper agreement does not independently
/// validate projective normalization or invalid-weight behavior.
#[test]
fn matrix4_assumed_homogeneous_batches_match_single_lane_transforms() {
    let transform = Matrix4::new([
        [r(2), r(0), r(0), r(100)],
        [r(0), r(3), r(0), r(200)],
        [r(0), r(0), r(4), r(300)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let directions = [
        Vector4::new([r(5), r(7), r(11), r(0)]),
        Vector4::new([r(13), r(17), r(19), r(0)]),
        Vector4::new([r(23), r(29), r(31), r(0)]),
    ];
    let points = [
        Vector4::new([r(5), r(7), r(11), r(1)]),
        Vector4::new([r(13), r(17), r(19), r(1)]),
        Vector4::new([r(23), r(29), r(31), r(1)]),
    ];

    let expected_directions = directions
        .iter()
        .map(|vector| transform.transform_vec4_direction(vector))
        .collect::<Vec<_>>();
    let expected_points = points
        .iter()
        .map(|vector| transform.transform_vec4_point(vector))
        .collect::<Vec<_>>();
    assert_eq!(
        transform
            .transform_vec4_direction_batch(&directions)
            .unwrap(),
        expected_directions
    );
    assert_eq!(
        transform.transform_vec4_point_batch(&points).unwrap(),
        expected_points
    );

    let directions3 = [
        Vector3::new([r(5), r(7), r(11)]),
        Vector3::new([r(13), r(17), r(19)]),
        Vector3::new([r(23), r(29), r(31)]),
    ];
    let points3 = [
        Point3::new(r(5), r(7), r(11)),
        Point3::new(r(13), r(17), r(19)),
        Point3::new(r(23), r(29), r(31)),
    ];
    assert_eq!(
        transform.transform_direction3_batch(&directions3).unwrap(),
        directions3
            .iter()
            .map(|direction| transform.transform_direction3(direction))
            .collect::<Vec<_>>()
    );
    assert_eq!(
        transform.transform_point3_batch(&points3).unwrap(),
        points3
            .iter()
            .map(|point| transform.transform_point3(point).unwrap())
            .collect::<Vec<_>>()
    );

    let identity = Matrix4::identity();
    assert_eq!(
        identity.transform_vec4_direction(&directions[0]),
        directions[0]
    );
    assert_eq!(identity.transform_vec4_point(&points[0]), points[0]);
    assert_eq!(
        identity.transform_vec4_direction(&directions[1]),
        directions[1]
    );
    assert_eq!(identity.transform_vec4_point(&points[1]), points[1]);
    assert_eq!(
        identity.transform_vec4_direction(&directions[2]),
        directions[2]
    );
    assert_eq!(identity.transform_vec4_point(&points[2]), points[2]);
    assert_eq!(
        identity
            .transform_vec4_direction_batch(&directions)
            .unwrap(),
        directions.to_vec()
    );
    assert_eq!(
        identity.transform_vec4_point_batch(&points).unwrap(),
        points.to_vec()
    );
}

/// Checks determinant -198, inverse/product composition and three inverse modes.
///
/// The nontriangular, nonaffine integer fixture contains zero entries. Checked
/// and inactive-signal inverses must match the ordinary result; no trace assertion
/// identifies the route or independently verifies every inverse entry.
#[test]
fn matrix4_inverse_and_determinant_cover_general_integer_matrix() {
    let matrix = Matrix4::new([
        [r(1), r(2), r(3), r(4)],
        [r(0), r(1), r(4), r(2)],
        [r(5), r(6), r(0), r(1)],
        [r(2), r(7), r(1), r(3)],
    ]);

    assert_eq!(matrix.determinant(), r(-198));
    let inverse = matrix.clone().inverse().unwrap();
    assert_eq!(matrix.clone() * inverse.clone(), Matrix4::identity());
    assert_eq!(matrix.clone().inverse_checked().unwrap(), inverse);
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()).unwrap(),
        inverse
    );
}

/// Checks a fully nonzero rational determinant against the literal 75933/5000.
///
/// Authored tenths include reduced integer and dyadic entries. The current
/// determinant implementation forms twelve 2×2 minors and combines them in six
/// signed products; this test asserts the value, not internal work or dispatch counts.
#[test]
fn matrix4_dense_fractional_determinant_uses_exact_value() {
    let matrix = Matrix4::new([
        [frac(11, 10), frac(2, 10), frac(3, 10), frac(4, 10)],
        [frac(5, 10), frac(17, 10), frac(7, 10), frac(-8, 10)],
        [frac(9, 10), frac(-10, 10), frac(23, 10), frac(12, 10)],
        [frac(-13, 10), frac(14, 10), frac(-15, 10), frac(19, 10)],
    ]);

    assert_eq!(matrix.determinant(), frac(75_933, 5_000));
}

/// Checks a rational 4×4 negative square against the product of two computed inverses.
#[test]
fn matrix4_negative_power_matches_repeated_inverse_product() {
    let matrix = Matrix4::new([
        [r(2), r(0), r(1), r(0)],
        [r(1), r(3), r(0), r(1)],
        [r(0), r(2), r(1), r(0)],
        [r(1), r(0), r(0), r(2)],
    ]);
    let inverse = matrix.clone().inverse().unwrap();

    assert_eq!(matrix.powi(-2).unwrap(), inverse.clone() * inverse);
}

/// Checks inverse/product identities on dyadic, authored-tenths, and mixed-prime data.
///
/// Also compares two negative-square constructions. Authored tenths may reduce to
/// different denominators; these fixtures do not all certify one shared denominator.
#[test]
fn targeted_fractional_matrix_forms_round_trip_exactly() {
    let dyadic3 = Matrix3::new([
        [frac(9, 8), frac(3, 16), frac(-5, 8)],
        [frac(7, 4), frac(-11, 8), frac(13, 16)],
        [frac(5, 8), frac(17, 16), frac(19, 8)],
    ]);
    let equal_den4 = Matrix4::new([
        [frac(11, 10), frac(2, 10), frac(3, 10), frac(4, 10)],
        [frac(5, 10), frac(17, 10), frac(7, 10), frac(-8, 10)],
        [frac(9, 10), frac(-10, 10), frac(23, 10), frac(12, 10)],
        [frac(-13, 10), frac(14, 10), frac(-15, 10), frac(19, 10)],
    ]);
    let mixed_prime4 = Matrix4::new([
        [frac(7, 3), frac(-5, 7), frac(11, 13), frac(13, 5)],
        [frac(17, 11), frac(-19, 17), frac(23, 19), frac(-29, 23)],
        [frac(31, 29), frac(37, 31), frac(-41, 37), frac(43, 41)],
        [frac(-47, 43), frac(53, 47), frac(59, 53), frac(61, 59)],
    ]);

    let dyadic3_inverse = dyadic3.clone().inverse().unwrap();
    assert_eq!(dyadic3.clone() * dyadic3_inverse, Matrix3::identity());
    assert_eq!(
        dyadic3.clone().powi(-2).unwrap(),
        dyadic3.clone().inverse().unwrap() * dyadic3.inverse().unwrap()
    );

    let equal_den4_inverse = equal_den4.clone().inverse().unwrap();
    assert_eq!(equal_den4.clone() * equal_den4_inverse, Matrix4::identity());
    assert_eq!(
        equal_den4.clone().powi(-2).unwrap(),
        equal_den4.clone().inverse().unwrap() * equal_den4.inverse().unwrap()
    );

    let mixed_prime4_inverse = mixed_prime4.clone().inverse().unwrap();
    assert_eq!(
        mixed_prime4.clone() * mixed_prime4_inverse,
        Matrix4::identity()
    );
}

/// Checks scalar broadcasting against literal results for all nine entries, including off-diagonals.
#[test]
fn matrix_scalar_add_and_subtract_are_componentwise() {
    let matrix = Matrix3::new([[r(1), r(2), r(3)], [r(4), r(5), r(6)], [r(7), r(8), r(9)]]);

    assert_eq!(
        matrix.clone() + r(1),
        Matrix3::new([[r(2), r(3), r(4)], [r(5), r(6), r(7)], [r(8), r(9), r(10)],])
    );
    assert_eq!(
        matrix - r(2),
        Matrix3::new([[r(-1), r(0), r(1)], [r(2), r(3), r(4)], [r(5), r(6), r(7)],])
    );
}

/// Checks row delimiters, exact rational display and alternate diagnostic decimals.
///
/// The half and quarter fixture expects rational fractions under default formatting
/// and decimals under alternate formatting. It does not test outer precision
/// forwarding or lossless serialization of arbitrary scalar expressions.
#[test]
fn matrix_display_forwards_real_formatting() {
    let half = frac(1, 2);
    let quarter = frac(1, 4);
    let matrix = Matrix3::new([
        [half, r(2), r(3)],
        [r(4), quarter, r(6)],
        [r(7), r(8), r(9)],
    ]);

    assert_eq!(format!("{matrix}"), "[[1/2, 2, 3], [4, 1/4, 6], [7, 8, 9]]");
    assert_eq!(
        format!("{matrix:#}"),
        "[[0.5, 2, 3], [4, 0.25, 6], [7, 8, 9]]"
    );
}

/// Exercises singular rejection across inverse schedules, powers and division.
///
/// Two identical integer rows force a zero determinant. Require DivideByZero
/// for that matrix and for scalar division by zero. Check the invertible control
/// by composition and by comparing the inverse with the minus-one power.
#[test]
fn checked_matrix_inverse_rejects_singular_matrices() {
    let singular = Matrix3::new([[r(1), r(2), r(3)], [r(1), r(2), r(3)], [r(0), r(0), r(1)]]);
    let invertible = Matrix3::new([[r(1), r(2), r(3)], [r(0), r(1), r(4)], [r(5), r(6), r(0)]]);
    let signal = abort_signal();

    assert_eq!(singular.clone().inverse(), Err(Problem::DivideByZero));
    assert_eq!(
        singular.clone().inverse_checked_with_abort(&signal),
        Err(Problem::DivideByZero)
    );
    assert_eq!(singular.clone().powi(-1), Err(Problem::DivideByZero));
    assert_eq!(
        Matrix3::identity() / singular.clone(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        Matrix3::identity() / Real::zero(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(singular.inverse_checked(), Err(Problem::DivideByZero));
    assert_eq!(
        invertible.clone() * invertible.clone().inverse_checked().unwrap(),
        Matrix3::identity()
    );
    assert_eq!(
        invertible.clone()
            * invertible
                .clone()
                .inverse_checked_with_abort(&signal)
                .unwrap(),
        Matrix3::identity()
    );
    assert_eq!(
        invertible
            .clone()
            .powi_checked_with_abort(-1, &signal)
            .unwrap(),
        invertible.inverse_checked_with_abort(&signal).unwrap()
    );
}

/// Checks diagonal reciprocal entries across ordinary, checked and inactive-signal inversion.
#[test]
fn matrix4_diagonal_inverse_preserves_off_diagonal_zeros() {
    let matrix = Matrix4::new([
        [r(2), r(0), r(0), r(0)],
        [r(0), r(4), r(0), r(0)],
        [r(0), r(0), r(5), r(0)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let expected = Matrix4::new([
        [frac(1, 2), r(0), r(0), r(0)],
        [r(0), frac(1, 4), r(0), r(0)],
        [r(0), r(0), frac(1, 5), r(0)],
        [r(0), r(0), r(0), r(1)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected);
    assert_eq!(matrix.clone().inverse_checked().unwrap(), expected);
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()).unwrap(),
        expected
    );
}

/// Checks exact sixths for a uniform scale across three inverse entry points.
///
/// The assertions establish result semantics, not the number of reciprocal constructions.
#[test]
fn matrix4_uniform_scale_inverse_returns_four_exact_sixths() {
    let matrix = Matrix4::new([
        [r(6), r(0), r(0), r(0)],
        [r(0), r(6), r(0), r(0)],
        [r(0), r(0), r(6), r(0)],
        [r(0), r(0), r(0), r(6)],
    ]);
    let expected = Matrix4::new([
        [frac(1, 6), r(0), r(0), r(0)],
        [r(0), frac(1, 6), r(0), r(0)],
        [r(0), r(0), frac(1, 6), r(0)],
        [r(0), r(0), r(0), frac(1, 6)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected);
    assert_eq!(matrix.clone().inverse_checked().unwrap(), expected);
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()).unwrap(),
        expected
    );
}

/// Checks known uniform inversion and ordinary inversion against literal sixths on all four axes.
#[test]
fn matrix4_known_uniform_scale_inverse_matches_matrix_inverse() {
    let scale = r(6);
    let matrix = Matrix4::uniform_scale(scale);
    let expected = Matrix4::new([
        [frac(1, 6), r(0), r(0), r(0)],
        [r(0), frac(1, 6), r(0), r(0)],
        [r(0), r(0), frac(1, 6), r(0)],
        [r(0), r(0), r(0), frac(1, 6)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected);
    assert_eq!(Matrix4::uniform_scale_inverse(r(6)).unwrap(), expected);
}

/// Checks translation inversion against independently negated offsets.
///
/// The known-translation division helper is compared with ordinary division on
/// a non-affine dividend; that comparison alone is not an independent quotient oracle.
#[test]
fn matrix4_known_affine_translation_matches_generic_paths() {
    let translation = [r(3), r(-5), r(7)];
    let matrix = Matrix4::affine_translation(translation.clone());
    let expected_inverse = Matrix4::affine_translation([r(-3), r(5), r(-7)]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected_inverse);
    assert_eq!(
        Matrix4::affine_translation_inverse(translation.clone()),
        expected_inverse
    );

    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);

    assert_eq!(
        numerator.clone().div_affine_translation(translation),
        (numerator / matrix).unwrap()
    );
}

/// Enumerate small integer XY blocks with a translated, reflected Z axis.
/// A determinant formula independently predicts singularity and each
/// inverse entry. Dot products stay defined even for a missing direction.
#[test]
fn frame_dot_products_and_affine_solutions_have_distinct_domains() {
    let left = Matrix4::from_row_major(std::array::from_fn(|i| r(i as i32 + 1)));
    let mut singular = 0;
    let mut orthogonal = 0;
    for code in 0..625_i32 {
        let [a, b, c, d] = std::array::from_fn(|i| (code / 5_i32.pow(i as u32)) % 5 - 2);
        let linear = [[a, b, 0], [c, d, 0], [0, 0, -1]].map(|row| row.map(r));
        let t = [r(3), r(-5), r(7)];
        let forward = Matrix4::from_affine(linear.clone(), t.clone());
        let dots = Matrix4::frame_dot_products(linear.clone(), t.clone());
        let product = left.clone().mul_frame_dot_products(linear, t);
        let tx = 5 * c - 3 * a;
        let ty = 5 * d - 3 * b;
        assert_eq!(
            dots,
            Matrix4::new(
                [[a, c, 0, tx], [b, d, 0, ty], [0, 0, -1, 7], [0, 0, 0, 1]].map(|row| row.map(r))
            )
        );
        for i in 0..4 {
            let k = 4 * i as i32 + 1;
            let expected = [
                a * k + b * (k + 1),
                c * k + d * (k + 1),
                -k - 2,
                k * tx + (k + 1) * ty + 7 * (k + 2) + k + 3,
            ];
            assert_eq!(product[i], expected.map(r));
        }
        let det = a * d - b * c;
        if det == 0 {
            singular += 1;
            assert_eq!(forward.clone().inverse(), Err(Problem::DivideByZero));
            assert_eq!(
                forward.clone().inverse_checked(),
                Err(Problem::DivideByZero)
            );
            assert_eq!(left.clone() / forward.clone(), Err(Problem::DivideByZero));
            assert_eq!(
                left.clone().div_matrix_checked(forward),
                Err(Problem::DivideByZero)
            );
            continue;
        }
        let ratio = |n: i32| frac(i64::from(n * det.signum()), u64::from(det.unsigned_abs()));
        let expected = Matrix4::new([
            [ratio(d), ratio(-b), r(0), ratio(-3 * d - 5 * b)],
            [ratio(-c), ratio(a), r(0), ratio(3 * c + 5 * a)],
            [r(0), r(0), r(-1), r(7)],
            [r(0), r(0), r(0), r(1)],
        ]);
        let unit_axes = a * a + c * c == 1 && b * b + d * d == 1 && a * b + c * d == 0;
        orthogonal += usize::from(unit_axes);
        assert_eq!(dots == expected, unit_axes);
        assert_eq!(forward.clone().inverse().unwrap(), expected);
        assert_eq!(forward.clone().inverse_checked().unwrap(), expected);
        let quotient = (left.clone() / forward.clone()).unwrap();
        assert_eq!(
            left.clone().div_matrix_checked(forward.clone()).unwrap(),
            quotient
        );
        assert_eq!(quotient.clone() * forward, left);
        if unit_axes {
            assert_eq!(product, quotient);
        }
    }
    assert_eq!((singular, orthogonal), (129, 8));
}

/// Keep the original positive-Z scale, shear and repeated-column failures.
/// Check the point displacement and direction maps with a nonzero origin.
#[test]
fn frame_dots_do_not_undo_a_general_affine_map() {
    for (a, b, d) in [(2, 0, 1), (1, 1, 1), (1, 1, 0)] {
        let block = [[a, b, 0], [0, d, 0], [0, 0, 1]].map(|row| row.map(r));
        let origin = [r(3), r(-5), r(7)];
        let forward = Matrix4::from_affine(block.clone(), origin.clone());
        let dots = Matrix4::frame_dot_products(block.clone(), origin.clone());
        let product = Matrix4::identity().mul_frame_dot_products(block, origin);
        assert_eq!(dots, product);
        assert_eq!(
            dots.transform_point3(&Point3::new(r(4), r(-3), r(10)))
                .unwrap(),
            Point3::new(r(a), r(b + 2 * d), r(3))
        );
        assert_eq!(
            dots.transform_direction3(&Vector3::new([r(1), r(2), r(3)])),
            Vector3::new([r(a), r(b + 2 * d), r(3)])
        );
        assert_ne!(dots * forward.clone(), Matrix4::identity());
        if d == 0 {
            assert_eq!(forward.clone().inverse(), Err(Problem::DivideByZero));
            assert_eq!(Matrix4::identity() / forward, Err(Problem::DivideByZero));
        } else {
            let inverse = forward.clone().inverse().unwrap();
            assert_eq!(inverse.clone() * forward.clone(), Matrix4::identity());
            assert_eq!((Matrix4::identity() / forward).unwrap(), inverse);
        }
    }
}

/// Three column dots per frame translation and four more for the fused
/// product must suffice without general multiplication or a reciprocal.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn frame_dot_dispatch_counts() {
    use hyperreal::dispatch_trace as trace;
    let linear = [[1, 1, 0], [0, 1, 0], [0, 0, 1]].map(|row| row.map(r));
    let origin = [r(3), r(-5), r(7)];
    trace::reset();
    let (forward, dots, product) = trace::with_recording(|| {
        let forward = Matrix4::from_affine(linear.clone(), origin.clone());
        let dots = Matrix4::frame_dot_products(linear.clone(), origin.clone());
        let product = forward.clone().mul_frame_dot_products(linear, origin);
        (forward, dots, product)
    });
    let counts = trace::take_trace();
    for (op, path, n) in [
        ("constructor", "from-affine4", 1),
        ("constructor", "frame-dot-products4", 1),
        ("method", "mul-frame-dot-products4", 1),
        ("helper", "affine-translation-dot3-active-exact", 10),
    ] {
        assert_eq!(counts.path_count("hyperlattice_matrix", op, path), n);
    }
    assert_eq!(counts.layer_count("hyperlattice_matrix"), 13);
    assert_eq!(product, forward * dots);
}

/// Check the dot-product inverse of a quarter turn against literal
/// entries and compare its fused right product to matrix division.
#[test]
fn matrix4_known_affine_orthonormal_matches_generic_paths() {
    let linear = [[r(0), r(-1), r(0)], [r(1), r(0), r(0)], [r(0), r(0), r(1)]];
    let translation = [r(3), r(-5), r(7)];
    let matrix = Matrix4::from_affine(linear.clone(), translation.clone());
    let expected_inverse = Matrix4::new([
        [r(0), r(1), r(0), r(5)],
        [r(-1), r(0), r(0), r(3)],
        [r(0), r(0), r(1), r(-7)],
        [r(0), r(0), r(0), r(1)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected_inverse);
    assert_eq!(
        Matrix4::frame_dot_products(linear.clone(), translation.clone()),
        expected_inverse
    );

    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);

    assert_eq!(
        numerator
            .clone()
            .mul_frame_dot_products(linear, translation),
        (numerator / matrix).unwrap()
    );
}

/// Checks a signed-axis layout against a literal inverse, then compares related application paths.
///
/// Division and vector/batch application are compared with ordinary matrix
/// operations on the same valid permutation. These comparisons do not validate
/// duplicate-axis inputs or independently prove all signed permutations.
#[test]
fn matrix4_known_signed_permutation_matches_generic_paths() {
    let rows = [
        SignedAxis4::PosY,
        SignedAxis4::NegX,
        SignedAxis4::PosW,
        SignedAxis4::NegZ,
    ];
    let matrix = Matrix4::from_signed_rows(rows);
    let permutation = SignedPermutation4::new(rows).unwrap();
    let expected_inverse = Matrix4::new([
        [r(0), r(-1), r(0), r(0)],
        [r(1), r(0), r(0), r(0)],
        [r(0), r(0), r(0), r(-1)],
        [r(0), r(0), r(1), r(0)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected_inverse);
    assert_eq!(
        Matrix4::signed_permutation_inverse(permutation),
        expected_inverse
    );

    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);

    assert_eq!(
        numerator.clone().div_signed_permutation(permutation),
        (numerator / matrix.clone()).unwrap()
    );

    let vector = Vector4::new([r(2), r(3), r(5), r(7)]);
    let batch = [vector.clone(), Vector4::new([r(11), r(13), r(17), r(19)])];

    assert_eq!(
        Matrix4::transform_signed_rows(rows, &vector),
        matrix.clone() * vector
    );
    assert_eq!(
        Matrix4::transform_signed_rows_batch(rows, &batch).unwrap(),
        batch
            .iter()
            .cloned()
            .map(|item| matrix.clone() * item)
            .collect::<Vec<_>>()
    );
}

/// Enumerate all 8⁴ choices of four signed coordinates. A permutation
/// uses every column once. A missing column makes X P = I impossible.
/// Test forward selection even on those singular inputs, and check both
/// inverse identities and a dense right solve on all 4! × 2⁴ bijections.
#[test]
fn every_signed_row_layout_distinguishes_selection_from_inversion() {
    use SignedAxis4::{NegW, NegX, NegY, NegZ, PosW, PosX, PosY, PosZ};
    let axes = [PosX, NegX, PosY, NegY, PosZ, NegZ, PosW, NegW];
    let entries = [2, 3, 5, 7];
    let vector = Vector4::new(entries.map(r));
    let left = Matrix4::from_row_major(std::array::from_fn(|i| r(i as i32 + 1)));
    let mut valid = 0;
    for bits in 0..4096_usize {
        let codes: [usize; 4] = std::array::from_fn(|i| (bits >> (3 * i)) & 7);
        let columns = codes.map(|c| c / 2);
        let signs = codes.map(|c| if c % 2 == 0 { 1 } else { -1 });
        let rows = codes.map(|c| axes[c]);
        let matrix = Matrix4::from_signed_rows(rows);
        for i in 0..4 {
            for (j, entry) in matrix[i].iter().enumerate() {
                assert_eq!(*entry, r(if columns[i] == j { signs[i] } else { 0 }));
            }
        }
        let expected = Vector4::new(std::array::from_fn(|i| r(entries[columns[i]] * signs[i])));
        assert_eq!(Matrix4::transform_signed_rows(rows, &vector), expected);
        assert_eq!(
            Matrix4::transform_signed_rows_batch(rows, std::slice::from_ref(&vector)).unwrap(),
            [expected]
        );
        let recognized = matrix.structural_facts().signed_permutation;
        let checked = SignedPermutation4::new(rows);
        if (0..4).any(|j| !columns.contains(&j)) {
            assert_eq!(checked, Err(Problem::StructureMismatch));
            assert_eq!(recognized, None);
            continue;
        }
        valid += 1;
        let permutation = checked.unwrap();
        assert_eq!(permutation.rows(), rows);
        assert_eq!(recognized, Some(permutation));
        let inverse = Matrix4::signed_permutation_inverse(permutation);
        assert_eq!(matrix.clone() * inverse.clone(), Matrix4::identity());
        assert_eq!(inverse * matrix.clone(), Matrix4::identity());
        let quotient = left.clone().div_signed_permutation(permutation);
        for i in 0..4 {
            for j in 0..4 {
                assert_eq!(
                    quotient[i][j],
                    r(signs[j] * (4 * i + columns[j] + 1) as i32)
                );
            }
        }
        assert_eq!(quotient * matrix, left);
    }
    assert_eq!(valid, 384);
}

/// The proof describes its own immutable selector copy. Neither editing a
/// returned array nor changing a source matrix updates the other objects.
#[test]
fn signed_permutation_evidence_is_bound_to_its_rows() {
    use SignedAxis4::{NegW, NegX, PosX, PosY, PosZ};
    let mut matrix = Matrix4::from_signed_rows([PosX, PosY, PosZ, NegW]);
    let original = matrix.clone();
    let permutation = matrix.structural_facts().signed_permutation.unwrap();
    let mut edited = permutation.rows();
    edited[1] = NegX;
    assert_eq!(
        SignedPermutation4::new(edited),
        Err(Problem::StructureMismatch)
    );
    matrix[1][0] = r(-1);
    matrix[1][1] = r(0);
    assert_eq!(matrix.structural_facts().signed_permutation, None);
    assert_eq!(Matrix4::from_signed_rows(edited), matrix);
    assert_eq!(Matrix4::from_signed_rows(permutation.rows()), original);
    assert_eq!(
        original.div_signed_permutation(permutation),
        Matrix4::identity()
    );
}

/// Each specialized call enters its matrix schedule once. Batch length
/// affects the copies and negations, without nested vector dispatch.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn signed_permutation_dispatch_counts() {
    use SignedAxis4::{NegW, NegX, PosY, PosZ};
    use hyperreal::dispatch_trace as trace;
    let rows = [NegW, PosZ, NegX, PosY];
    let input = [Vector4::new([r(1), r(2), r(3), r(4)]), Vector4::zero()];
    trace::reset();
    let (matrix, inverse, quotient, vector, batch) = trace::with_recording(|| {
        let permutation = SignedPermutation4::new(rows).unwrap();
        let matrix = Matrix4::from_signed_rows(rows);
        let inverse = Matrix4::signed_permutation_inverse(permutation);
        let quotient = matrix.clone().div_signed_permutation(permutation);
        let vector = Matrix4::transform_signed_rows(rows, &input[0]);
        let batch = Matrix4::transform_signed_rows_batch(rows, &input).unwrap();
        (matrix, inverse, quotient, vector, batch)
    });
    let counts = trace::take_trace();
    for (operation, path) in [
        ("constructor", "signed-permutation4"),
        ("constructor", "signed-permutation4-inverse"),
        ("method", "div-signed-permutation4"),
        ("method", "transform-signed-permutation4-vector"),
        ("method", "transform-signed-permutation4-batch"),
    ] {
        assert_eq!(counts.path_count("hyperlattice_matrix", operation, path), 1);
    }
    assert_eq!(counts.layer_count("hyperlattice_matrix"), 5);
    assert_eq!(matrix * inverse, Matrix4::identity());
    assert_eq!(quotient, Matrix4::identity());
    assert_eq!(vector, Vector4::new([r(-4), r(3), r(-1), r(2)]));
    assert_eq!(batch, [vector, Vector4::zero()]);
}

/// Checks known and ordinary diagonal inverses against independently specified rational entries.
#[test]
fn matrix4_known_diagonal_inverse_matches_matrix_inverse() {
    let diagonal = [r(2), r(3), r(5), r(7)];
    let matrix = Matrix4::diagonal(diagonal);
    let expected = Matrix4::new([
        [frac(1, 2), r(0), r(0), r(0)],
        [r(0), frac(1, 3), r(0), r(0)],
        [r(0), r(0), frac(1, 5), r(0)],
        [r(0), r(0), r(0), frac(1, 7)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected);
    assert_eq!(
        Matrix4::diagonal_inverse([r(2), r(3), r(5), r(7)]).unwrap(),
        expected
    );
}

/// Checks known-diagonal division against ordinary division on fixed rational operands.
///
/// This is path agreement and does not independently count reciprocal or scaling work.
#[test]
fn matrix4_known_diagonal_division_matches_matrix_division() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let diagonal = [r(2), r(3), r(5), r(7)];
    let divisor = Matrix4::diagonal(diagonal.clone());

    assert_eq!(
        numerator.clone().div_diagonal(diagonal).unwrap(),
        (numerator / divisor).unwrap()
    );
}

/// Compares fused diagonal division/vector application with a materialized quotient for weight 13.
///
/// This is exact path agreement on a rational fixture, not an independent quotient oracle.
#[test]
fn matrix4_known_diagonal_div_vector_matches_matrix_division() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let diagonal = [r(2), r(3), r(5), r(7)];
    let vector = Vector4::new([r(5), r(7), r(11), r(13)]);
    let divisor = Matrix4::diagonal(diagonal.clone());

    assert_eq!(
        numerator.div_diagonal_vector(diagonal, &vector).unwrap(),
        (numerator / divisor).unwrap() * vector
    );
}

/// Checks fused w=0 action against a materialized quotient for an invertible diagonal divisor.
///
/// The nonaffine numerator exercises a nonzero output weight.
#[test]
fn matrix4_known_diagonal_div_vector_direction_matches_matrix_division() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let diagonal = [r(2), r(3), r(5), r(7)];
    let vector = Vector4::new([r(5), r(7), r(11), r(0)]);
    let divisor = Matrix4::diagonal(diagonal.clone());

    assert_eq!(
        numerator.div_diagonal_vector(diagonal, &vector).unwrap(),
        (numerator / divisor).unwrap() * vector
    );
}

/// Compare spatial prescaling with a full quotient acting on the w=0 embedding.
/// The fourth divisor of the materialized quotient is immaterial to that action.
#[test]
fn matrix4_known_diagonal_div_vector_direction_only_matches_matrix_division() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let diagonal = [r(2), r(3), r(5), r(7)];
    let vector = Vector4::new([r(5), r(7), r(11), r(0)]);
    let divisor = Matrix4::diagonal(diagonal);
    let direction = Vector3::new([r(5), r(7), r(11)]);
    assert_eq!(
        numerator
            .div_diagonal_direction_vector([r(2), r(3), r(5)], &direction)
            .unwrap(),
        (numerator / divisor).unwrap() * vector
    );
}

/// Spatial division uses only the first three columns. The last row still
/// maps (1,2,3,0) to weight 14. A zero fourth divisor prevents full division
/// and non-direction action, even when the input weight is unresolved.
#[test]
fn diagonal_direction_action_does_not_require_a_full_quotient() {
    let matrix = Matrix4::new(
        [[1, 0, 0, 11], [0, 1, 0, -13], [0, 0, 1, 17], [1, 2, 3, 4]].map(|row| row.map(r)),
    );
    let xyz = Vector3::new([r(2), r(6), r(15)]);
    let expected = Vector4::new([r(1), r(2), r(3), r(14)]);
    assert_eq!(
        matrix
            .div_diagonal_direction_vector([r(2), r(3), r(5)], &xyz)
            .unwrap(),
        expected
    );
    let direction = Vector4::new([r(2), r(6), r(15), r(0)]);
    for fourth in [r(0), unknown_zero(), r(-7)] {
        assert_eq!(
            matrix
                .div_diagonal_vector([r(2), r(3), r(5), fourth], &direction)
                .unwrap(),
            expected
        );
    }
    let singular = [r(2), r(3), r(5), r(0)];
    assert_eq!(
        matrix.clone().div_diagonal(singular.clone()),
        Err(Problem::DivideByZero)
    );
    for weight in [r(1), r(-1), r(3), unknown_zero()] {
        let input = Vector4::new([r(2), r(6), r(15), weight]);
        assert_eq!(
            matrix.div_diagonal_vector(singular.clone(), &input),
            Err(Problem::DivideByZero)
        );
    }
}

/// A zero input coordinate never licenses division by a zero spatial scale.
#[test]
fn diagonal_direction_requires_all_three_spatial_divisors() {
    for axis in 0..3 {
        let mut scales = [r(2), r(3), r(5)];
        scales[axis] = r(0);
        let [a, b, c] = scales.clone();
        assert_eq!(
            Matrix4::identity().div_diagonal_direction_vector(scales.clone(), &Vector3::zero()),
            Err(Problem::DivideByZero)
        );
        assert_eq!(
            Matrix4::identity().div_diagonal_vector([a, b, c, r(1)], &Vector4::zero()),
            Err(Problem::DivideByZero)
        );
        assert_eq!(
            Matrix3::identity().div_diagonal_vector(scales, &Vector3::zero()),
            Err(Problem::DivideByZero)
        );
    }
}

/// Check the spatial reciprocal count and distinguish the diagonal
/// shortcut from the four-row action of a projective bottom row.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn diagonal_direction_prescaling_dispatch() {
    use hyperreal::dispatch_trace as trace;
    let mut matrix = Matrix4::identity();
    let direction = Vector3::new([r(2), r(6), r(15)]);
    for (weight, path) in [
        (0, "transform-vector4-direction-diagonal-facts"),
        (1, "transform-vector4-batch-direction"),
    ] {
        matrix[3][0] = r(weight);
        let scales = [r(2), r(3), r(5)];
        trace::reset();
        let output =
            trace::with_recording(|| matrix.div_diagonal_direction_vector(scales, &direction));
        let counts = trace::take_trace();
        assert_eq!(output, Ok(Vector4::new([r(1), r(2), r(3), r(weight)])));
        assert_eq!(counts.operation_count("real", "inverse"), 3);
        assert_eq!(
            counts.path_count(
                "hyperlattice_matrix",
                "method",
                "div-diagonal4-vector-direction-only"
            ),
            1
        );
        assert_eq!(counts.path_count("hyperlattice_matrix", "helper", path), 1);
        assert_eq!(counts.layer_count("hyperlattice_matrix"), 2);
    }
}

/// Compares fused diagonal division/point application with a materialized quotient at unit w scale.
#[test]
fn matrix4_known_diagonal_div_vector_point_matches_matrix_division() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let diagonal = [r(2), r(3), r(5), r(1)];
    let vector = Vector4::new([r(5), r(7), r(11), r(1)]);
    let divisor = Matrix4::diagonal(diagonal.clone());

    assert_eq!(
        numerator.div_diagonal_vector(diagonal, &vector).unwrap(),
        (numerator / divisor).unwrap() * vector
    );
}

/// Compares fused point application with materialized division when d3=7 rescales w.
///
/// The numerator is projective; this checks composition, not an independent inverse oracle.
#[test]
fn matrix4_known_diagonal_div_vector_point_scaled_w() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let diagonal = [r(2), r(3), r(5), r(7)];
    let vector = Vector4::new([r(5), r(7), r(11), r(1)]);
    let divisor = Matrix4::diagonal(diagonal.clone());

    assert_eq!(
        numerator.div_diagonal_vector(diagonal, &vector).unwrap(),
        (numerator / divisor).unwrap() * vector
    );
}

/// Exercise both named orientations at every off-diagonal position of one size.
/// For i ≠ j, Eij² = 0, so the inverse of I + 3 Eij is I − 3 Eij.
/// An entry in the wrong half violates the named contract even for zero RHS.
macro_rules! triangular_shape_cases {
    ($matrix:ident, $n:literal) => {{
        let reject = |a: &$matrix, upper: bool, problem| {
            let identity = $matrix::identity();
            let zero = $matrix::zero();
            let results = if upper {
                [
                    a.clone().upper_triangular_inverse(),
                    a.clone().upper_triangular_inverse_checked(),
                    identity.clone().div_upper_triangular(a.clone()),
                    identity.div_upper_triangular_checked(a.clone()),
                    zero.clone().div_upper_triangular(a.clone()),
                    zero.div_upper_triangular_checked(a.clone()),
                ]
            } else {
                [
                    a.clone().lower_triangular_inverse(),
                    a.clone().lower_triangular_inverse_checked(),
                    identity.clone().div_lower_triangular(a.clone()),
                    identity.div_lower_triangular_checked(a.clone()),
                    zero.clone().div_lower_triangular(a.clone()),
                    zero.div_lower_triangular_checked(a.clone()),
                ]
            };
            for result in results {
                assert_eq!(result, Err(problem));
            }
        };
        for i in 0..$n {
            for j in 0..$n {
                if i == j {
                    continue;
                }
                let mut a = $matrix::identity();
                let mut expected = $matrix::identity();
                a[i][j] = r(3);
                expected[i][j] = r(-3);
                let upper = i < j;
                reject(&a, !upper, Problem::StructureMismatch);
                assert_eq!(expected.clone() * a.clone(), $matrix::identity());
                assert_eq!(a.clone().inverse_checked().unwrap(), expected);
                assert_eq!(
                    $matrix::identity().div_matrix_checked(a.clone()).unwrap(),
                    expected
                );

                let quotient = if upper {
                    assert_eq!(
                        a.clone().upper_triangular_inverse_checked().unwrap(),
                        expected
                    );
                    expected
                        .clone()
                        .div_upper_triangular_checked(a.clone())
                        .unwrap()
                } else {
                    assert_eq!(
                        a.clone().lower_triangular_inverse_checked().unwrap(),
                        expected
                    );
                    expected
                        .clone()
                        .div_lower_triangular_checked(a.clone())
                        .unwrap()
                };
                let mut twice = $matrix::identity();
                twice[i][j] = r(-6);
                assert_eq!(quotient, twice);
                assert_eq!(quotient * a.clone(), expected);

                a[i][j] = unknown_zero();
                assert_eq!(a[i][j].zero_status(), ZeroKnowledge::Unknown);
                reject(&a, !upper, Problem::UnknownZero);
                assert_eq!(a[i][j].zero_status(), ZeroKnowledge::Unknown);
            }
        }

        // A later witness proves a mismatch despite the first unknown.
        // A zero pivot cannot establish singularity until shape is known.
        for (upper, first, last) in [
            (true, (1, 0), ($n - 1, $n - 2)),
            (false, (0, 1), ($n - 2, $n - 1)),
        ] {
            let mut a = $matrix::identity();
            a[0][0] = Real::zero();
            a[first.0][first.1] = unknown_zero();
            reject(&a, upper, Problem::UnknownZero);
            a[last.0][last.1] = Real::pi();
            reject(&a, upper, Problem::StructureMismatch);
            a[first.0][first.1] = Real::zero();
            a[last.0][last.1] = Real::zero();
            reject(&a, upper, Problem::DivideByZero);
        }
    }};
}

/// Check all six possible off-diagonal mutations of the 3×3 identity.
#[test]
fn matrix3_triangular_operations_check_the_current_operand() {
    triangular_shape_cases!(Matrix3, 3);
}

/// Check all twelve possible off-diagonal mutations of the 4×4 identity.
#[test]
fn matrix4_triangular_operations_check_the_current_operand() {
    triangular_shape_cases!(Matrix4, 4);
}

/// The trigonometric identity has no cheap zero proof when first built.
/// Exact reduction must admit it without a separate warm-up call.
#[test]
fn triangular_shape_accepts_an_uncached_symbolic_zero() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero = &sine * &sine + &cosine * &cosine - Real::one();
    assert_eq!(zero.zero_status(), ZeroKnowledge::Unknown);
    let mut a = Matrix3::identity();
    a[1][0] = zero;
    assert_eq!(
        a.clone().upper_triangular_inverse_checked(),
        Ok(Matrix3::identity())
    );
    assert_eq!(
        Matrix3::identity().div_upper_triangular(a),
        Ok(Matrix3::identity())
    );
}

/// A later exact reduction can prove the matrix is not lower triangular,
/// even when an earlier entry has no rational form. The difference from
/// the unit-circle identity is exactly 2⁻⁶⁰ and cannot be rounded away.
#[test]
fn triangular_shape_detects_symbolic_nonzero_after_an_unknown() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let mut a = Matrix3::identity();
    a[0][1] = unknown_zero();
    a[1][2] = &sine * &sine + &cosine * &cosine - (r(1) - frac(1, 1_u64 << 60));
    assert_eq!(a[1][2].zero_status(), ZeroKnowledge::Unknown);
    assert_eq!(
        a.lower_triangular_inverse_checked(),
        Err(Problem::StructureMismatch)
    );
}

/// A stopped symbolic shape check can be retried on the same matrix.
/// A structural mismatch in another entry settles the question before reduction.
#[test]
fn triangular_shape_defers_reduction_and_observes_cancellation() {
    use std::sync::atomic::Ordering;
    let signal = abort_signal();
    let mut a = Matrix4::identity();
    a[0][1] = unknown_zero();
    a[0][1].abort(signal.clone());
    signal.store(true, Ordering::Relaxed);
    a[2][3] = r(1);
    assert_eq!(
        a.clone().lower_triangular_inverse(),
        Err(Problem::StructureMismatch)
    );
    a[2][3] = r(0);
    assert_eq!(
        Matrix4::zero().div_lower_triangular_checked(a.clone()),
        Err(Problem::Cancelled)
    );
    signal.store(false, Ordering::Relaxed);
    assert_eq!(
        Matrix4::zero().div_lower_triangular_checked(a),
        Err(Problem::UnknownZero)
    );
}

/// On rejection, check the discardable entries exactly once, before any
/// pivot guard or reciprocal. This fixture needs no numerical sign search.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn triangular_shape_precedes_checked_pivots() {
    use hyperreal::dispatch_trace as trace;
    let mut right = Matrix4::identity();
    right[1][0] = unknown_zero();
    let left = Matrix4::zero();
    trace::reset();
    let result = trace::with_recording(|| left.div_upper_triangular_checked(right));
    assert_eq!(result, Err(Problem::UnknownZero));
    let rows = trace::take_trace();
    assert_eq!(rows.path_count("real", "zero_status", "zero-scale"), 5);
    assert_eq!(
        rows.path_count("real", "zero_status", "scaled-computable"),
        1
    );
    assert_eq!(rows.operation_count("hyperlattice", "zero_guard"), 0);
    assert_eq!(rows.operation_count("real", "certified_sign_until"), 0);
    assert_eq!(rows.operation_count("real", "inverse"), 0);
}

/// Checks a triangular inverse by composition with identity and agreement across paths.
///
/// The named, checked and inactive-signal results are compared with the ordinary
/// inverse; this fixture does not supply an independent literal inverse matrix.
#[test]
fn matrix4_known_upper_triangular_inverse_matches_matrix_inverse() {
    let matrix = Matrix4::new([
        [r(2), r(3), r(5), r(7)],
        [r(0), r(11), r(13), r(17)],
        [r(0), r(0), r(19), r(23)],
        [r(0), r(0), r(0), r(29)],
    ]);
    let inverse = matrix.clone().inverse().unwrap();

    assert_eq!(matrix.clone() * inverse.clone(), Matrix4::identity());
    assert_eq!(matrix.clone().upper_triangular_inverse().unwrap(), inverse);
    assert_eq!(
        matrix.clone().upper_triangular_inverse_checked().unwrap(),
        inverse
    );
    assert_eq!(matrix.clone().inverse_checked().unwrap(), inverse);
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()).unwrap(),
        inverse
    );
}

/// Checks a triangular inverse by composition with identity and agreement across paths.
///
/// The named, checked and inactive-signal results are compared with the ordinary
/// inverse; this fixture does not supply an independent literal inverse matrix.
#[test]
fn matrix4_known_lower_triangular_inverse_matches_matrix_inverse() {
    let matrix = Matrix4::new([
        [r(2), r(0), r(0), r(0)],
        [r(3), r(11), r(0), r(0)],
        [r(5), r(13), r(19), r(0)],
        [r(7), r(17), r(23), r(29)],
    ]);
    let inverse = matrix.clone().inverse().unwrap();

    assert_eq!(matrix.clone() * inverse.clone(), Matrix4::identity());
    assert_eq!(matrix.clone().lower_triangular_inverse().unwrap(), inverse);
    assert_eq!(
        matrix.clone().lower_triangular_inverse_checked().unwrap(),
        inverse
    );
    assert_eq!(matrix.clone().inverse_checked().unwrap(), inverse);
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()).unwrap(),
        inverse
    );
}

/// Checks singular triangular rejection through named, ordinary checked and inactive-signal inverses.
///
/// The diagonal product vanishes exactly. All three calls must report DivideByZero.
#[test]
fn matrix4_known_upper_triangular_inverse_checked_rejects_singular_divisor() {
    let matrix = Matrix4::new([
        [r(2), r(3), r(5), r(7)],
        [r(0), r(0), r(13), r(17)],
        [r(0), r(0), r(19), r(23)],
        [r(0), r(0), r(0), r(29)],
    ]);

    assert_eq!(
        matrix.clone().upper_triangular_inverse_checked(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(matrix.clone().inverse_checked(), Err(Problem::DivideByZero));
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()),
        Err(Problem::DivideByZero)
    );
}

/// Checks singular triangular rejection through named, ordinary checked and inactive-signal inverses.
///
/// The diagonal product vanishes exactly. All three calls must report DivideByZero.
#[test]
fn matrix4_known_lower_triangular_inverse_checked_rejects_singular_divisor() {
    let matrix = Matrix4::new([
        [r(2), r(0), r(0), r(0)],
        [r(3), r(11), r(0), r(0)],
        [r(5), r(13), r(0), r(0)],
        [r(7), r(17), r(23), r(29)],
    ]);

    assert_eq!(
        matrix.clone().lower_triangular_inverse_checked(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(matrix.clone().inverse_checked(), Err(Problem::DivideByZero));
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()),
        Err(Problem::DivideByZero)
    );
}

/// Compares known and ordinary upper-triangular division with multiplication by a computed inverse.
///
/// The expected quotient shares matrix kernels with the tested paths; it is a
/// composition witness rather than an independent rational oracle.
#[test]
fn matrix4_known_upper_triangular_div_matrix_matches_matrix_division() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let divisor = Matrix4::new([
        [r(2), r(3), r(5), r(7)],
        [r(0), r(11), r(13), r(17)],
        [r(0), r(0), r(19), r(23)],
        [r(0), r(0), r(0), r(29)],
    ]);

    let expected = numerator.clone() * divisor.clone().inverse().unwrap();
    assert_eq!(
        numerator
            .clone()
            .div_upper_triangular(divisor.clone())
            .unwrap(),
        expected
    );
    assert_eq!(numerator.clone() / divisor.clone(), Ok(expected));
}

/// Compares known and ordinary lower-triangular division with multiplication by a computed inverse.
#[test]
fn matrix4_known_lower_triangular_div_matrix_matches_matrix_division() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let divisor = Matrix4::new([
        [r(2), r(0), r(0), r(0)],
        [r(3), r(11), r(0), r(0)],
        [r(5), r(13), r(19), r(0)],
        [r(7), r(17), r(23), r(29)],
    ]);

    let expected = numerator.clone() * divisor.clone().inverse().unwrap();
    assert_eq!(
        numerator
            .clone()
            .div_lower_triangular(divisor.clone())
            .unwrap(),
        expected
    );
    assert_eq!(numerator.clone() / divisor.clone(), Ok(expected));
}

/// Checks checked and inactive-signal division against ordinary triangular division.
///
/// The false flag exercises signal-accepting dispatch, not cancellation behavior.
#[test]
fn matrix4_known_upper_triangular_div_matrix_checked_matches_ordinary() {
    let numerator = Matrix4::new([
        [r(2), r(6), r(15), r(28)],
        [r(10), r(12), r(25), r(42)],
        [r(14), r(18), r(35), r(56)],
        [r(22), r(24), r(45), r(70)],
    ]);
    let divisor = Matrix4::new([
        [r(2), r(3), r(5), r(7)],
        [r(0), r(11), r(13), r(17)],
        [r(0), r(0), r(19), r(23)],
        [r(0), r(0), r(0), r(29)],
    ]);
    let expected = (numerator.clone() / divisor.clone()).unwrap();

    assert_eq!(
        numerator
            .clone()
            .div_matrix_checked(divisor.clone())
            .unwrap(),
        expected
    );
    assert_eq!(
        numerator
            .clone()
            .div_matrix_checked_with_abort(divisor, &abort_signal())
            .unwrap(),
        expected
    );
}

/// Checks the known-scale constructor and ordinary inverse against explicit sixths.
#[test]
fn matrix3_known_uniform_scale_inverse_matches_matrix_inverse() {
    let scale = r(6);
    let matrix = Matrix3::uniform_scale(scale);
    let expected = Matrix3::new([
        [frac(1, 6), r(0), r(0)],
        [r(0), frac(1, 6), r(0)],
        [r(0), r(0), frac(1, 6)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected);
    assert_eq!(Matrix3::uniform_scale_inverse(r(6)).unwrap(), expected);
}

/// Checks known-diagonal and ordinary inverse paths against independent rational reciprocals.
#[test]
fn matrix3_known_diagonal_inverse_matches_matrix_inverse() {
    let diagonal = [r(2), r(3), r(5)];
    let matrix = Matrix3::diagonal(diagonal);
    let expected = Matrix3::new([
        [frac(1, 2), r(0), r(0)],
        [r(0), frac(1, 3), r(0)],
        [r(0), r(0), frac(1, 5)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected);
    assert_eq!(
        Matrix3::diagonal_inverse([r(2), r(3), r(5)]).unwrap(),
        expected
    );
}

/// Checks an explicit rational triangular inverse across named and ordinary paths.
///
/// Inactive-signal and checked variants must match the same expected entries.
#[test]
fn matrix3_known_upper_triangular_inverse_matches_matrix_inverse() {
    let matrix = Matrix3::new([[r(2), r(3), r(5)], [r(0), r(7), r(11)], [r(0), r(0), r(13)]]);
    let expected = Matrix3::new([
        [frac(1, 2), frac(-3, 14), frac(-1, 91)],
        [r(0), frac(1, 7), frac(-11, 91)],
        [r(0), r(0), frac(1, 13)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected);
    assert_eq!(matrix.clone().upper_triangular_inverse().unwrap(), expected);
    assert_eq!(
        matrix.clone().upper_triangular_inverse_checked().unwrap(),
        expected
    );
    assert_eq!(matrix.clone().inverse_checked().unwrap(), expected);
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()).unwrap(),
        expected
    );
}

/// Checks an explicit rational triangular inverse across named and ordinary paths.
///
/// Inactive-signal and checked variants must match the same expected entries.
#[test]
fn matrix3_known_lower_triangular_inverse_matches_matrix_inverse() {
    let matrix = Matrix3::new([[r(2), r(0), r(0)], [r(3), r(5), r(0)], [r(7), r(11), r(13)]]);
    let expected = Matrix3::new([
        [frac(1, 2), r(0), r(0)],
        [frac(-3, 10), frac(1, 5), r(0)],
        [frac(-1, 65), frac(-11, 65), frac(1, 13)],
    ]);

    assert_eq!(matrix.clone().inverse().unwrap(), expected);
    assert_eq!(matrix.clone().lower_triangular_inverse().unwrap(), expected);
    assert_eq!(
        matrix.clone().lower_triangular_inverse_checked().unwrap(),
        expected
    );
    assert_eq!(matrix.clone().inverse_checked().unwrap(), expected);
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()).unwrap(),
        expected
    );
}

/// Checks singular triangular rejection through named, ordinary checked and inactive-signal inverses.
///
/// The diagonal product vanishes exactly. All three calls must report DivideByZero.
#[test]
fn matrix3_known_upper_triangular_inverse_checked_rejects_singular_divisor() {
    let matrix = Matrix3::new([[r(2), r(3), r(5)], [r(0), r(0), r(11)], [r(0), r(0), r(13)]]);

    assert_eq!(
        matrix.clone().upper_triangular_inverse_checked(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(matrix.clone().inverse_checked(), Err(Problem::DivideByZero));
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()),
        Err(Problem::DivideByZero)
    );
}

/// Checks singular triangular rejection through named, ordinary checked and inactive-signal inverses.
///
/// The diagonal product vanishes exactly. All three calls must report DivideByZero.
#[test]
fn matrix3_known_lower_triangular_inverse_checked_rejects_singular_divisor() {
    let matrix = Matrix3::new([[r(2), r(0), r(0)], [r(3), r(11), r(0)], [r(5), r(13), r(0)]]);

    assert_eq!(
        matrix.clone().lower_triangular_inverse_checked(),
        Err(Problem::DivideByZero)
    );
    assert_eq!(matrix.clone().inverse_checked(), Err(Problem::DivideByZero));
    assert_eq!(
        matrix.inverse_checked_with_abort(&abort_signal()),
        Err(Problem::DivideByZero)
    );
}

/// Compares named and ordinary upper-triangular division with multiplication by the computed inverse.
///
/// This is agreement between related matrix paths, not an independent quotient oracle.
#[test]
fn matrix3_known_upper_triangular_div_matrix_matches_matrix_division() {
    let numerator = Matrix3::new([
        [r(2), r(6), r(15)],
        [r(10), r(12), r(25)],
        [r(14), r(18), r(35)],
    ]);
    let divisor = Matrix3::new([[r(2), r(3), r(5)], [r(0), r(7), r(11)], [r(0), r(0), r(13)]]);
    let expected = numerator.clone() * divisor.clone().inverse().unwrap();

    assert_eq!(
        numerator
            .clone()
            .div_upper_triangular(divisor.clone())
            .unwrap(),
        expected
    );
    assert_eq!(numerator.clone() / divisor.clone(), Ok(expected));
}

/// Compares named and ordinary lower-triangular division with multiplication by the computed inverse.
#[test]
fn matrix3_known_lower_triangular_div_matrix_matches_matrix_division() {
    let numerator = Matrix3::new([
        [r(2), r(6), r(15)],
        [r(10), r(12), r(25)],
        [r(14), r(18), r(35)],
    ]);
    let divisor = Matrix3::new([[r(2), r(0), r(0)], [r(3), r(5), r(0)], [r(7), r(11), r(13)]]);
    let expected = numerator.clone() * divisor.clone().inverse().unwrap();

    assert_eq!(
        numerator
            .clone()
            .div_lower_triangular(divisor.clone())
            .unwrap(),
        expected
    );
    assert_eq!(numerator.clone() / divisor.clone(), Ok(expected));
}

/// Checks agreement of ordinary, generic checked and named checked upper-triangular division.
#[test]
fn matrix3_known_upper_triangular_div_matrix_checked_matches_ordinary() {
    let numerator = Matrix3::new([[r(3), r(1), r(4)], [r(1), r(5), r(9)], [r(2), r(6), r(5)]]);
    let divisor = Matrix3::new([[r(2), r(3), r(5)], [r(0), r(7), r(11)], [r(0), r(0), r(13)]]);
    let expected = numerator
        .clone()
        .div_matrix_checked(divisor.clone())
        .unwrap();

    let ordinary = (numerator.clone() / divisor.clone()).unwrap();
    assert_eq!(expected, ordinary);
    assert_eq!(
        numerator.div_upper_triangular_checked(divisor).unwrap(),
        ordinary,
    );
}

/// Checks known-diagonal division against ordinary division on the same rational inputs.
#[test]
fn matrix3_known_diagonal_division_matches_matrix_division() {
    let numerator = Matrix3::new([
        [r(2), r(6), r(15)],
        [r(10), r(12), r(25)],
        [r(14), r(18), r(35)],
    ]);
    let diagonal = [r(2), r(3), r(5)];
    let divisor = Matrix3::diagonal(diagonal.clone());

    assert_eq!(
        numerator.clone().div_diagonal(diagonal).unwrap(),
        (numerator / divisor).unwrap()
    );
}

/// Compares reciprocal-prescaled vector application with a materialized 3×3 diagonal quotient.
#[test]
fn matrix3_known_diagonal_div_vector_matches_matrix_division() {
    let numerator = Matrix3::new([
        [r(2), r(6), r(15)],
        [r(10), r(12), r(25)],
        [r(14), r(18), r(35)],
    ]);
    let diagonal = [r(2), r(3), r(5)];
    let vector = Vector3::new([r(5), r(7), r(11)]);
    let divisor = Matrix3::diagonal(diagonal.clone());

    assert_eq!(
        numerator.div_diagonal_vector(diagonal, &vector).unwrap(),
        (numerator / divisor).unwrap() * vector
    );
}

/// Checks the right-division identity `quotient * divisor = numerator` on rational data.
#[test]
fn matrix3_division_solves_right_division() {
    let numerator = Matrix3::new([[r(3), r(1), r(4)], [r(1), r(5), r(9)], [r(2), r(6), r(5)]]);
    let divisor = Matrix3::new([[r(2), r(0), r(1)], [r(1), r(3), r(0)], [r(0), r(2), r(1)]]);

    let quotient = (numerator.clone() / divisor.clone()).unwrap();

    assert_eq!(quotient * divisor, numerator);
}

/// Compares ordinary, checked, and inactive-signal 3×3 division on rational inputs.
///
/// This is wrapper agreement; the false flag does not test cancellation.
#[test]
fn checked_matrix3_division_matches_ordinary_right_division() {
    let numerator = Matrix3::new([[r(4), r(2), r(7)], [r(0), r(3), r(1)], [r(5), r(8), r(6)]]);
    let divisor = Matrix3::new([[r(1), r(2), r(0)], [r(0), r(1), r(3)], [r(2), r(0), r(1)]]);
    let signal = abort_signal();

    let ordinary = (numerator.clone() / divisor.clone()).unwrap();

    assert_eq!(
        numerator
            .clone()
            .div_matrix_checked(divisor.clone())
            .unwrap(),
        ordinary
    );
    assert_eq!(
        numerator
            .div_matrix_checked_with_abort(divisor, &signal)
            .unwrap(),
        ordinary
    );
}

/// Checks the 4×4 right-division identity on an explicitly invertible rational divisor.
#[test]
fn matrix4_division_solves_right_division() {
    let numerator = Matrix4::new([
        [r(1), r(3), r(5), r(7)],
        [r(2), r(4), r(6), r(8)],
        [r(9), r(7), r(5), r(3)],
        [r(8), r(6), r(4), r(2)],
    ]);
    let divisor = Matrix4::new([
        [r(2), r(0), r(1), r(0)],
        [r(1), r(3), r(0), r(1)],
        [r(0), r(2), r(1), r(0)],
        [r(1), r(0), r(0), r(2)],
    ]);

    let quotient = (numerator.clone() / divisor.clone()).unwrap();

    assert_eq!(quotient * divisor, numerator);
}

/// Checks typed `UnknownZero` from checked inverse and abort-aware inverse/division.
///
/// The near-zero sine difference has unknown cheap status; this fixture does not
/// assert that its represented value is mathematically zero.
#[test]
fn checked_matrix_inverse_rejects_unknown_zero_pivots() {
    let matrix = Matrix3::new([
        [unknown_zero(), r(0), r(0)],
        [r(0), r(1), r(0)],
        [r(0), r(0), r(1)],
    ]);
    let signal = abort_signal();

    assert_eq!(matrix.clone().inverse_checked(), Err(Problem::UnknownZero));
    assert_eq!(
        matrix.clone().inverse_checked_with_abort(&signal),
        Err(Problem::UnknownZero)
    );
    assert_eq!(
        Matrix3::identity().div_matrix_checked_with_abort(matrix, &signal),
        Err(Problem::UnknownZero)
    );
}

/// Checks exact componentwise halving with an initially unset cooperative abort flag.
///
/// This fixture exercises successful signal-aware division, not cancellation
/// latency or behavior with an already-set flag.
#[test]
fn checked_matrix_scalar_division_accepts_abort_signal() {
    let matrix = Matrix3::new([
        [r(2), r(4), r(6)],
        [r(8), r(10), r(12)],
        [r(14), r(16), r(18)],
    ]);
    let signal = abort_signal();

    assert_eq!(
        matrix.div_scalar_checked_with_abort(r(2), &signal).unwrap(),
        Matrix3::new([[r(1), r(2), r(3)], [r(4), r(5), r(6)], [r(7), r(8), r(9)]])
    );
}

/// Bound the inverse when the top-left entry u is an unresolved sine difference.
///
/// The determinant is 1+u. The mean value theorem gives -2⁻⁶⁰ < u < 0
/// because cosine lies strictly between zero and one on the argument interval.
/// Thus s = 1/(1+u) satisfies 0 < s−1 < 2⁻⁵⁹. Check the signed ranges of
/// all nine entries against the cofactor formula using certified enclosures.
/// These ranges distinguish s from one without asserting symbolic equality.
#[test]
fn ordinary_inverse_scales_the_adjugate_with_an_unresolved_entry() {
    let matrix = Matrix3::new([
        [unknown_zero(), r(0), r(1)],
        [r(1), r(1), r(0)],
        [r(0), r(1), r(1)],
    ]);

    assert_eq!(matrix[0][0].zero_status(), ZeroKnowledge::Unknown);
    #[cfg(feature = "hyperreal-dispatch-trace")]
    let inverse = {
        use hyperreal::dispatch_trace as trace;
        trace::reset();
        let inverse = trace::with_recording(|| matrix.inverse()).unwrap();
        let counts = trace::take_trace();
        assert_eq!(
            counts.path_count("hyperlattice_matrix", "helper", "matrix3-scaled-adjugate"),
            1
        );
        assert_eq!(
            counts.path_count("hyperlattice_matrix", "helper", "mul-sub-pruned"),
            9
        );
        assert_eq!(counts.operation_count("real", "inverse"), 1);
        inverse
    };
    #[cfg(not(feature = "hyperreal-dispatch-trace"))]
    let inverse = matrix.inverse().unwrap();

    // Each pair (k, sign) represents sign * (k + (s-1)).
    let entries = [
        [(1, 1), (1, 1), (1, -1)],
        [(1, -1), (0, -1), (1, 1)],
        [(1, 1), (0, 1), (0, -1)],
    ];
    for (i, row) in entries.into_iter().enumerate() {
        for (j, (k, sign)) in row.into_iter().enumerate() {
            let [lo, hi] = inverse[i][j].certified_rational_interval(-90).unwrap();
            assert!(lo <= hi);
            let (lo, hi) = if sign > 0 { (lo, hi) } else { (-hi, -lo) };
            let base = hyperlattice::Rational::from(k);
            assert!(lo > base);
            assert!(hi < base + hyperlattice::Rational::fraction(1, 1 << 59).unwrap());
        }
    }
}

/// Checks exact permutation coordinates plus rational, sign and nonzero facts on fractional data.
#[test]
fn hyperreal_matrix_transform_preserves_exact_rational_facts() {
    let permutation = Matrix3::new([
        [frac(0, 1), frac(1, 1), frac(0, 1)],
        [frac(1, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(0, 1), frac(1, 1)],
    ]);
    let input = Vector3::new([frac(1, 2), frac(-3, 4), frac(5, 6)]);
    let output = permutation * input;

    assert_eq!(output, Vector3::new([frac(-3, 4), frac(1, 2), frac(5, 6)]));
    assert!(output[0].structural_facts().exact_rational);
    assert!(output[1].structural_facts().exact_rational);
    assert!(output[2].structural_facts().exact_rational);
    assert_eq!(output[0].structural_facts().sign, Some(RealSign::Negative));
    assert_eq!(output[1].structural_facts().sign, Some(RealSign::Positive));
    assert_eq!(output[2].structural_facts().sign, Some(RealSign::Positive));
    assert_eq!(output[0].zero_status(), ZeroKnowledge::NonZero);
    assert_eq!(output[1].zero_status(), ZeroKnowledge::NonZero);
}

/// Checks identity preserves a fractional vector and its rational/sign facts, including a zero lane.
#[test]
fn hyperreal_matrix_transform_identity_preserves_facts() {
    let identity = Matrix3::new([
        [frac(1, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(1, 1), frac(0, 1)],
        [frac(0, 1), frac(0, 1), frac(1, 1)],
    ]);
    let input = Vector3::new([frac(3, 4), frac(-2, 3), frac(0, 1)]);

    let output = identity * input.clone();

    assert_eq!(output, input);
    assert!(output[0].structural_facts().exact_rational);
    assert!(output[1].structural_facts().exact_rational);
    assert!(output[2].structural_facts().exact_rational);
    assert_eq!(output[0].structural_facts().sign, Some(RealSign::Positive));
    assert_eq!(output[1].structural_facts().sign, Some(RealSign::Negative));
    assert_eq!(output[2].structural_facts().sign, Some(RealSign::Zero));
}

/// Checks diagonal scales, a collapsed z lane and homogeneous one with exact values and facts.
#[test]
fn hyperreal_matrix_diagonal_transform_collapses_z_and_preserves_weight() {
    let diagonal_scale = Matrix4::new([
        [frac(-3, 2), frac(0, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(4, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(0, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(0, 1), frac(0, 1), frac(1, 1)],
    ]);
    let input = Vector4::new([frac(2, 3), frac(-1, 2), frac(-9, 1), frac(1, 1)]);

    let output = diagonal_scale * input;

    assert_eq!(
        output,
        Vector4::new([frac(-1, 1), frac(-2, 1), frac(0, 1), frac(1, 1)]),
    );
    assert!(output[0].structural_facts().exact_rational);
    assert!(output[1].structural_facts().exact_rational);
    assert!(output[2].structural_facts().exact_rational);
    assert!(output[3].structural_facts().exact_rational);
    assert_eq!(output[0].structural_facts().sign, Some(RealSign::Negative));
    assert_eq!(output[1].structural_facts().sign, Some(RealSign::Negative));
    assert_eq!(output[2].structural_facts().sign, Some(RealSign::Zero));
    assert_eq!(output[3].structural_facts().sign, Some(RealSign::Positive));
    assert_eq!(output[2].zero_status(), ZeroKnowledge::Zero);
}

/// Checks literal fractional translations for w=1 and unchanged directions for w=0, with exact scalar facts.
#[test]
fn hyperreal_matrix_transform_preserves_homogeneous_direction_points_semantics() {
    let translation = Matrix4::new([
        [frac(1, 1), frac(0, 1), frac(0, 1), frac(11, 10)],
        [frac(0, 1), frac(1, 1), frac(0, 1), frac(-3, 2)],
        [frac(0, 1), frac(0, 1), frac(1, 1), frac(7, 5)],
        [frac(0, 1), frac(0, 1), frac(0, 1), frac(1, 1)],
    ]);
    let point = Vector4::new([frac(6, 1), frac(7, 1), frac(8, 1), frac(1, 1)]);
    let direction = Vector4::new([frac(6, 1), frac(7, 1), frac(8, 1), frac(0, 1)]);

    let translated_point = translation.clone() * point.clone();
    let transformed_direction = translation * direction.clone();

    assert_eq!(
        translated_point,
        Vector4::new([frac(71, 10), frac(11, 2), frac(47, 5), frac(1, 1)])
    );
    assert_eq!(transformed_direction, direction);
    for index in 0..4 {
        assert!(translated_point[index].structural_facts().exact_rational);
        assert!(
            transformed_direction[index]
                .structural_facts()
                .exact_rational
        );
    }
    assert_eq!(
        transformed_direction[3].structural_facts().zero,
        ZeroKnowledge::Zero
    );
    assert_eq!(
        translated_point[3].structural_facts().zero,
        ZeroKnowledge::NonZero
    );
}

/// Checks sparse direction output values and retained zero/nonzero status for all four lanes.
#[test]
fn hyperreal_matrix_transform_direction_zero_lane_facts() {
    let linear_matrix = Matrix4::new([
        [frac(-3, 2), frac(0, 1), frac(7, 2), frac(11, 10)],
        [frac(0, 1), frac(0, 1), frac(0, 1), frac(-3, 2)],
        [frac(0, 1), frac(4, 1), frac(0, 1), frac(7, 5)],
        [frac(0, 1), frac(0, 1), frac(0, 1), frac(1, 1)],
    ]);
    let direction = Vector4::new([frac(0, 1), frac(7, 1), frac(0, 1), frac(0, 1)]);

    let transformed_direction = linear_matrix * direction;

    // Keep zero-lane intent explicit so future constructor refactors
    // don’t silently broaden symbolic structure on known direction inputs.
    assert_eq!(transformed_direction[0], frac(-3, 2) * frac(0, 1));
    assert_eq!(transformed_direction[1], frac(0, 1));
    assert_eq!(transformed_direction[2], frac(28, 1));
    assert_eq!(transformed_direction[3], frac(0, 1));
    assert_eq!(transformed_direction[0].zero_status(), ZeroKnowledge::Zero);
    assert_eq!(transformed_direction[1].zero_status(), ZeroKnowledge::Zero);
    assert_eq!(transformed_direction[3].zero_status(), ZeroKnowledge::Zero);
    assert_eq!(
        transformed_direction[2].zero_status(),
        ZeroKnowledge::NonZero
    );
}

/// Checks symbolic direction output sign, zero and rationality facts without requiring coordinate equality.
///
/// The active π term remains symbolic; the e coefficient multiplies an input zero.
/// Lane facts do not by themselves establish skipped products or reduced work.
#[test]
fn hyperreal_matrix_transform_symbolic_no_translation_zero_lane_facts() {
    let symbolic_linear = Matrix4::new([
        [Real::pi(), frac(0, 1), Real::e(), frac(0, 1)],
        [frac(0, 1), frac(0, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(-2, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(0, 1), frac(0, 1), frac(1, 1)],
    ]);
    let symbolic_direction = Vector4::new([frac(3, 1), frac(7, 1), frac(0, 1), frac(0, 1)]);

    let transformed = symbolic_linear * symbolic_direction;

    // Check lane-level zero/sign/rationality facts. These assertions do not
    // count scalar products or distinguish three- from four-term schedules.
    assert_eq!(transformed[0].zero_status(), ZeroKnowledge::NonZero);
    assert_eq!(transformed[1].zero_status(), ZeroKnowledge::Zero);
    assert_eq!(transformed[2].zero_status(), ZeroKnowledge::NonZero);
    assert_eq!(transformed[3].zero_status(), ZeroKnowledge::Zero);
    assert_eq!(
        transformed[0].structural_facts().sign,
        Some(RealSign::Positive)
    );
    assert_eq!(transformed[1].structural_facts().sign, Some(RealSign::Zero));
    assert_eq!(
        transformed[2].structural_facts().sign,
        Some(RealSign::Negative)
    );
    assert!(!transformed[0].structural_facts().exact_rational);
    assert!(transformed[2].structural_facts().exact_rational);
}

/// Checks a 3D diagonal transform with negative, zero and positive scales against exact coordinates and sign facts.
#[test]
fn hyperreal_matrix_transform_propagates_zero_and_sign() {
    let matrix = Matrix3::new([
        [frac(-2, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(0, 1), frac(0, 1)],
        [frac(0, 1), frac(0, 1), frac(5, 2)],
    ]);
    let input = Vector3::new([frac(3, 1), frac(7, 1), frac(-4, 1)]);

    let transformed = matrix * input;

    assert_eq!(
        transformed,
        Vector3::new([frac(-6, 1), frac(0, 1), frac(-10, 1)])
    );
    assert_eq!(
        transformed[0].structural_facts().sign,
        Some(RealSign::Negative)
    );
    assert_eq!(transformed[1].structural_facts().sign, Some(RealSign::Zero));
    assert_eq!(
        transformed[2].structural_facts().sign,
        Some(RealSign::Negative)
    );
    assert_eq!(transformed[0].zero_status(), ZeroKnowledge::NonZero);
    assert_eq!(transformed[1].zero_status(), ZeroKnowledge::Zero);
    assert_eq!(transformed[2].zero_status(), ZeroKnowledge::NonZero);
}

/// Compares 3D and mixed point/direction 4D batches with single-vector products.
///
/// Expected values share the scalar/matrix implementation; this is wrapper agreement.
#[test]
fn matrix_transform_batch_matches_pointwise_transform() {
    let matrix3 = Matrix3::new([[r(1), r(2), r(3)], [r(0), r(-2), r(1)], [r(-1), r(4), r(2)]]);
    let vectors3 = [
        Vector3::new([r(3), r(0), r(-2)]),
        Vector3::new([r(-4), r(5), r(7)]),
    ];
    let expected3 = [
        matrix3.clone() * vectors3[0].clone(),
        matrix3.clone() * vectors3[1].clone(),
    ];

    assert_eq!(matrix3.transform_vec3_batch(&vectors3).unwrap(), expected3);

    let matrix4 = Matrix4::new([
        [r(1), r(2), r(3), r(1)],
        [r(0), r(-2), r(1), r(4)],
        [r(-1), r(4), r(2), r(3)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let vectors4 = [
        Vector4::new([r(3), r(0), r(-2), r(1)]),
        Vector4::new([r(-4), r(5), r(7), r(1)]),
        Vector4::new([r(2), r(7), r(-3), r(0)]),
    ];
    let expected4 = [
        matrix4.clone() * vectors4[0].clone(),
        matrix4.clone() * vectors4[1].clone(),
        matrix4.clone() * vectors4[2].clone(),
    ];

    assert_eq!(matrix4.transform_vec4_batch(&vectors4).unwrap(), expected4);
}
