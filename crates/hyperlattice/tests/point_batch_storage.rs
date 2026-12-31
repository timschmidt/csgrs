//! Refuse matrix batch workspaces and results independently of scalar arithmetic.
//! Only this test binary installs the allocator and only the calling thread
//! can activate a refusal.

/// Exact integer lifts for matrix entries and Cartesian points.
mod common;

use common::r;
use hyperlattice::{BlasResult, Matrix3, Matrix4, Point3, Problem, Vector3, Vector4};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

thread_local! {
    /// Byte size of the next matching allocation to refuse, or zero when idle.
    static REFUSE: Cell<usize> = const { Cell::new(0) };
}

/// Forward all requests except one selected batch buffer to the system.
struct BatchAllocator;

/// Isolate the refusal from other integration targets.
#[global_allocator]
static ALLOCATOR: BatchAllocator = BatchAllocator;

// SAFETY: Successful allocations and all frees use System with the original
// layout. A rejected allocation returns null without calling the allocator.
unsafe impl GlobalAlloc for BatchAllocator {
    /// Consume a matching request once. Leave thread teardown unaffected.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let refused = REFUSE
            .try_with(|slot| slot.get() == layout.size() && slot.replace(0) != 0)
            .unwrap_or(false);
        if refused {
            std::ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    /// Release the original system allocation with its original layout.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

/// An empty call consumes no reservation. After either failure, retry
/// the complete batch with distinct exact coordinates in the same order.
#[test]
fn cartesian_batch_storage_and_retry() {
    let identity = Matrix4::identity();
    let input = [1, 2, 3].map(|i| Point3::new(r(i), r(-i), r(2 * i)));
    for size in [size_of::<Vector4>(), size_of::<Point3>()] {
        REFUSE.set(input.len() * size);
        let empty = identity.transform_point3_batch(&[]);
        let failed = identity.transform_point3_batch(&input);
        assert_eq!(REFUSE.replace(0), 0);
        assert_eq!(empty, Ok(Vec::new()));
        assert_eq!(failed, Err(Problem::Exhausted));
        assert_eq!(identity.transform_point3_batch(&input).unwrap(), input);
    }
}

/// With w=x the middle point lies at infinity. Reject the whole batch,
/// then recover exact finite points on both sides of the pole.
#[test]
fn projective_batch_rejects_zero_weight() {
    let matrix = Matrix4::new(
        [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]].map(|row| row.map(r)),
    );
    let [a, pole, b] = [-2, 0, 3].map(|x| Point3::new(r(x), r(6), r(-12)));
    assert_eq!(
        matrix.transform_point3_batch(&[a.clone(), pole, b.clone()]),
        Err(Problem::DivideByZero)
    );
    assert_eq!(
        matrix.transform_point3_batch(&[a, b]).unwrap(),
        [
            Point3::new(r(1), r(-3), r(6)),
            Point3::new(r(1), r(2), r(-4))
        ]
    );
}

/// Both storage modes must dispatch once per batch under every point schedule.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn point_batch_dispatch() {
    use hyperreal::dispatch_trace;
    let input = [1, 2, 3].map(|i| Point3::new(r(i), r(-i), r(2 * i)));
    let vectors = [1, 2, 3].map(|i| Vector4::new([r(i), r(-i), r(2 * i), r(1)]));
    for (rows, schedule) in [
        (
            [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
            "identity",
        ),
        (
            [[2, 0, 0, 1], [0, -3, 0, 0], [0, 0, 4, -1], [0, 0, 0, 1]],
            "affine-linear-diagonal",
        ),
        (
            [[1, 1, 0, 1], [0, 1, 0, 2], [0, 0, 1, 3], [0, 0, 0, 1]],
            "all-nonzero",
        ),
        (
            [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]],
            "no-translation",
        ),
        (
            [[1, 0, 0, 0], [1, 1, 0, 1], [0, 0, 1, 0], [0, 0, 0, 1]],
            "partial-translation",
        ),
    ] {
        let matrix = Matrix4::new(rows.map(|row| row.map(r)));
        for cartesian in [true, false] {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| {
                if cartesian {
                    matrix.transform_point3_batch(&input).unwrap();
                } else {
                    matrix.transform_vec4_point_batch(&vectors).unwrap();
                }
            });
            let trace = dispatch_trace::take_trace();
            for path in [
                "transform-vector-vec4-point-batch",
                "transform-vector4-point-batch-assumed",
            ] {
                assert_eq!(trace.path_count("hyperlattice_matrix", "method", path), 1);
            }
            let helper = format!("transform-vector4-point-batch-{schedule}-assumed");
            assert_eq!(
                trace.path_count("hyperlattice_matrix", "helper", &helper),
                1
            );
        }
    }
}

/// A repeated axis is legal for forward selection. Reject the vector
/// allocation atomically, then retry on the original symbolic coordinates.
#[test]
fn signed_row_batch_storage_and_retry() {
    use hyperlattice::{Real, SignedAxis4::*};

    let rows = [NegW, PosX, NegX, PosZ];
    let input = [2, 3, 5].map(|i| Vector4::new([Real::pi(), r(0), r(i), Real::e()]));
    REFUSE.set(size_of_val(&input));
    let empty = Matrix4::transform_signed_rows_batch(rows, &[]);
    let failed = Matrix4::transform_signed_rows_batch(rows, &input);
    assert_eq!(REFUSE.replace(0), 0);
    assert_eq!(empty, Ok(Vec::new()));
    assert_eq!(failed, Err(Problem::Exhausted));
    assert_eq!(
        Matrix4::transform_signed_rows_batch(rows, &input).unwrap(),
        [2, 3, 5].map(|i| Vector4::new([-Real::e(), Real::pi(), -Real::pi(), r(i)]))
    );
}

/// Refuse one buffer, leaving the input available for a complete retry.
/// Empty input must succeed without using the selected reservation.
fn check_reservation<T: PartialEq + std::fmt::Debug>(
    transform: impl Fn(&[T]) -> BlasResult<Vec<T>>,
    bytes: usize,
    input: &[T],
    expected: &[T],
) {
    REFUSE.set(bytes);
    let empty = transform(&[]);
    let failed = transform(input);
    assert_eq!(REFUSE.replace(0), 0);
    assert_eq!(empty, Ok(Vec::new()));
    assert_eq!(failed, Err(Problem::Exhausted));
    assert_eq!(transform(input).unwrap(), expected);
}

/// Check identity, diagonal and three-term paths, then refuse both
/// the w=0 embedding and the final xyz buffer for spatial directions.
#[test]
fn spatial_vector_storage_and_retry() {
    let input = [2, -3, 5].map(|x| Vector3::new([r(x), r(1), r(-2)]));
    for (rows, expected) in [
        (
            [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
            [[2, 1, -2], [-3, 1, -2], [5, 1, -2]],
        ),
        (
            [[2, 0, 0], [0, -3, 0], [0, 0, 4]],
            [[4, -3, -8], [-6, -3, -8], [10, -3, -8]],
        ),
        (
            [[1, 2, 0], [0, 1, 1], [1, 0, 1]],
            [[4, -1, 0], [-1, -1, -5], [7, -1, 3]],
        ),
    ] {
        let linear = rows.map(|row| row.map(r));
        let m3 = Matrix3::new(linear.clone());
        let m4 = Matrix4::from_affine(linear, [r(10), r(20), r(30)]);
        let expected = expected.map(|row| Vector3::new(row.map(r)));
        check_reservation(
            |v| m3.transform_vec3_batch(v),
            size_of_val(&input),
            &input,
            &expected,
        );
        for bytes in [size_of_val(&input), input.len() * size_of::<Vector4>()] {
            check_reservation(
                |v| m4.transform_direction3_batch(v),
                bytes,
                &input,
                &expected,
            );
        }
    }
}

/// Keep projective output weights and translation for points. A direction
/// omits the translation but can still acquire nonzero weight.
#[test]
fn homogeneous_vector_storage_and_retry() {
    let points = [2, -3, 5].map(|x| Vector4::new([r(x), r(1), r(-2), r(1)]));
    let directions = [2, -3, 5].map(|x| Vector4::new([r(x), r(1), r(-2), r(0)]));
    let bytes = size_of_val(&points);
    for (matrix, point_rows, direction_rows) in [
        (
            Matrix4::identity(),
            [[2, 1, -2, 1], [-3, 1, -2, 1], [5, 1, -2, 1]],
            [[2, 1, -2, 0], [-3, 1, -2, 0], [5, 1, -2, 0]],
        ),
        (
            Matrix4::affine_nonuniform_scale([r(2), r(-3), r(4)]),
            [[4, -3, -8, 1], [-6, -3, -8, 1], [10, -3, -8, 1]],
            [[4, -3, -8, 0], [-6, -3, -8, 0], [10, -3, -8, 0]],
        ),
        (
            projective(),
            [[7, -1, -2, 3], [2, -1, -2, -2], [10, -1, -2, 6]],
            [[4, -1, -2, 2], [-1, -1, -2, -3], [7, -1, -2, 5]],
        ),
    ] {
        let expected_points = point_rows.map(|row| Vector4::new(row.map(r)));
        let expected_directions = direction_rows.map(|row| Vector4::new(row.map(r)));
        check_reservation(
            |v| matrix.transform_vec4_point_batch(v),
            bytes,
            &points,
            &expected_points,
        );
        check_reservation(
            |v| matrix.transform_vec4_direction_batch(v),
            bytes,
            &directions,
            &expected_directions,
        );
        check_reservation(
            |v| matrix.transform_vec4_batch(v),
            bytes,
            &points,
            &expected_points,
        );
        check_reservation(
            |v| matrix.transform_vec4_batch(v),
            bytes,
            &directions,
            &expected_directions,
        );
    }
}

/// Map (x,y,z,w) to (x+2y+3w, -y, z, x+w) without dividing by weight.
fn projective() -> Matrix4 {
    Matrix4::new([[1, 2, 0, 3], [0, -1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 1]].map(|row| row.map(r)))
}

/// The first two weights establish a mixture. The second classification
/// pass must also recognize the negative weight later in the input.
/// The current temporary classification occupies one byte per vector.
#[test]
fn mixed_weight_workspace_and_retry() {
    let matrix = projective();
    let input = [[2, 1, -2, 1], [-3, 1, -2, 0], [5, 1, -2, -1]].map(|row| Vector4::new(row.map(r)));
    let expected =
        [[7, -1, -2, 3], [-1, -1, -2, -3], [4, -1, -2, 4]].map(|row| Vector4::new(row.map(r)));
    for bytes in [size_of_val(&input), input.len()] {
        check_reservation(|v| matrix.transform_vec4_batch(v), bytes, &input, &expected);
    }
}

/// Require one shared direction schedule per call in either storage mode.
/// A mixed homogeneous batch must reach its per-vector dispatch once.
#[cfg(feature = "hyperreal-dispatch-trace")]
#[test]
fn direction_and_mixed_batch_dispatch() {
    use hyperreal::dispatch_trace;
    let spatial = [Vector3::x(), Vector3::y()];
    let directions = [[1, 0, 0, 0], [0, 1, 0, 0]].map(|row| Vector4::new(row.map(r)));
    for (m, kind) in [(Matrix4::identity(), "diagonal"), (projective(), "linear")] {
        for embedded in [false, true] {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| {
                if embedded {
                    m.transform_direction3_batch(&spatial).unwrap();
                } else {
                    m.transform_vec4_direction_batch(&directions).unwrap();
                }
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count(
                    "hyperlattice_matrix",
                    "method",
                    "transform-vector-vec4-direction-batch"
                ),
                1
            );
            let path = format!("transform-vector4-direction-batch-{kind}-assumed");
            assert_eq!(trace.path_count("hyperlattice_matrix", "helper", &path), 1);
        }
    }
    let mixed = [0, 1, -1].map(|w| Vector4::new([r(2), r(1), r(-2), r(w)]));
    let matrix = projective();
    dispatch_trace::reset();
    dispatch_trace::with_recording(|| {
        matrix.transform_vec4_batch(&mixed).unwrap();
    });
    assert_eq!(
        dispatch_trace::take_trace().path_count(
            "hyperlattice_matrix",
            "method",
            "transform-vector4-batch-mixed"
        ),
        1
    );
}
