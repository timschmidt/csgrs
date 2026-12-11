//! Modeling categories and cause chains for projection, triangulation and mesh storage failures.
//! One-shot allocation refusals exercise public operations before retry on the same inputs.

use csgrs::errors::{ValidationError, ValidationErrorKind};
use hypercurve::{CurveError, UncertaintyReason};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

#[test]
/// Distinguishes unavailable storage, exhausted budget, undecided predicate and
/// unsupported representation, retaining source text and the storage category's stable string.
fn unavailable_storage_is_distinct_from_limits_invalid_input_and_undecided_predicates() {
    for (reason, expected) in [
        (
            UncertaintyReason::StorageUnavailable,
            ValidationErrorKind::ResourceUnavailable,
        ),
        (
            UncertaintyReason::BudgetExhausted,
            ValidationErrorKind::ResourceExhausted,
        ),
        (UncertaintyReason::Predicate, ValidationErrorKind::Undecided),
        (
            UncertaintyReason::Unsupported,
            ValidationErrorKind::Unsupported,
        ),
    ] {
        let source = CurveError::UncertainFiniteCurveProjection { reason };
        let error = ValidationError::from(source.clone());
        assert_eq!(error.kind(), expected);
        assert_eq!(
            std::error::Error::source(&error).unwrap().to_string(),
            source.to_string()
        );
    }
    let projected = ValidationError::from(CurveError::UncertainFiniteCurveProjection {
        reason: UncertaintyReason::StorageUnavailable,
    });
    assert_eq!(projected.kind(), ValidationErrorKind::ResourceUnavailable);
    assert_eq!(projected.kind().as_str(), "resource_unavailable");
}

/// Preserve the counter limit and its resource category at the modeling boundary.
#[test]
fn triangulation_count_limits_retain_their_native_causes() {
    for cause in [
        hypertri::Error::EarcutCounterOverflow,
        hypertri::Error::CollinearLineCountOverflow,
    ] {
        let error = ValidationError::from(cause.clone());
        assert_eq!(error.kind(), ValidationErrorKind::ResourceExhausted);
        assert_eq!(
            std::error::Error::source(&error).and_then(|source| source.downcast_ref()),
            Some(&cause),
        );
    }
}

thread_local! {
    /// Refuse one allocation on the calling test thread while a checked reservation runs.
    static REFUSE_NEXT: Cell<bool> = const { Cell::new(false) };
}

/// System allocator with a single thread-local refusal for checked reservation fixtures.
struct RefusingAllocator;

/// Limit the injected failure to this integration test executable.
#[global_allocator]
static ALLOCATOR: RefusingAllocator = RefusingAllocator;

// SAFETY: A refused request returns null. All successful allocations and
// deallocations use System with the caller's original layout.
unsafe impl GlobalAlloc for RefusingAllocator {
    /// Consume the armed refusal or delegate the request to the system allocator.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if REFUSE_NEXT
            .try_with(|armed| armed.replace(false))
            .unwrap_or(false)
        {
            std::ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    /// Release a successful allocation through the same system allocator.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

/// Refuse the membership append and the operation-local copy independently.
/// Retry both with the same facts and verify the exact constrained triangles.
#[test]
fn collinear_reservations_preserve_the_cause_and_retry() {
    use hypertri::cdt::CollinearPointFacts;
    use hypertri::cdt::constrained_triangulation_convex_hull_with_collinear_facts as triangulate;
    use hypertri::{
        Constraint, Point2, PredicatePolicy, TriangulationCertainty, TriangulationContext,
    };

    let points =
        [(0, 0), (1, 0), (2, 0), (1, 1)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let constraints = [[0, 1], [1, 2]].map(|[a, b]| Constraint::new(a, b));
    let context = TriangulationContext::new(PredicatePolicy::STRICT);
    let mut facts = CollinearPointFacts::new(TriangulationCertainty::Certified);
    REFUSE_NEXT.set(true);
    let append = facts.push_line(&[0, 1, 2]).unwrap_err();
    assert!(facts.is_empty());
    facts.push_line(&[0, 1, 2]).unwrap();
    REFUSE_NEXT.set(true);
    let copy = triangulate(&context, &points, &constraints, &facts).unwrap_err();
    for (error, stage) in [
        (append, "append collinear memberships"),
        (copy, "index collinear memberships"),
    ] {
        let hypertri::Error::ReservationFailed {
            operation,
            ref source,
        } = error
        else {
            panic!("unexpected reservation error: {error}");
        };
        assert_eq!(operation, stage);
        let mesh = hypermesh::HypermeshError::ReservationFailed {
            operation,
            source: source.clone(),
        };
        for wrapper in [ValidationError::from(error), ValidationError::from(mesh)] {
            assert_eq!(wrapper.kind(), ValidationErrorKind::ResourceUnavailable);
            assert!(
                std::error::Error::source(&wrapper)
                    .unwrap()
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
        }
    }
    let outcome = triangulate(&context, &points, &constraints, &facts).unwrap();
    assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
    let mut triangles = outcome.value;
    for triangle in &mut triangles {
        triangle.sort_unstable();
    }
    triangles.sort_unstable();
    assert_eq!(triangles, [[0, 1, 3], [1, 2, 3]]);
}

/// Refuse addressable storage at three public mesh entry points. The unchanged
/// tetrahedron must still certify, translate by zero and concatenate on retry.
#[test]
fn addressable_mesh_reservations_keep_the_operation_and_retry() {
    use hypermesh::{
        MeshContext, Point3, PredicatePolicy, Triangle, TriangleMesh, certify_convex_mesh,
    };

    let positions = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]
        .map(|(x, y, z)| Point3::new(x.into(), y.into(), z.into()));
    let triangles =
        [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]].map(|[a, b, c]| Triangle::new(a, b, c));
    let tetrahedron = TriangleMesh::new(positions.to_vec(), triangles.to_vec());
    let zero = TriangleMesh::new(vec![Point3::origin()], vec![]);
    let context = MeshContext::new(PredicatePolicy::STRICT);

    REFUSE_NEXT.set(true);
    let compact = certify_convex_mesh(&context, tetrahedron.as_ref()).unwrap_err();
    REFUSE_NEXT.set(true);
    let hull = csgrs::solid::minkowski_hull(&tetrahedron, &zero).unwrap_err();
    REFUSE_NEXT.set(true);
    let joined =
        TriangleMesh::try_concatenate(std::slice::from_ref(&tetrahedron)).unwrap_err();
    for (error, stage) in [
        (ValidationError::from(compact), "surface position indices"),
        (hull, "Minkowski vertex sums"),
        (
            ValidationError::from(joined),
            "mesh concatenation position reservation",
        ),
    ] {
        assert_eq!(
            error.kind(),
            ValidationErrorKind::ResourceUnavailable,
            "{stage}: {error}"
        );
        let ValidationError::Mesh(hypermesh::HypermeshError::ReservationFailed {
            operation,
            ..
        }) = &error
        else {
            panic!("missing mesh reservation: {error}");
        };
        assert_eq!(*operation, stage);
        assert!(
            std::error::Error::source(&error)
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
    }
    certify_convex_mesh(&context, tetrahedron.as_ref()).unwrap();
    let hull = csgrs::solid::minkowski_hull(&tetrahedron, &zero).unwrap();
    hull.validate_closed_pwn(&context).unwrap();
    assert_eq!(hull.positions.len(), 4);
    assert_eq!(hull.triangles.len(), 4);
    assert!(positions.iter().all(|p| hull.positions.contains(p)));
    let joined = TriangleMesh::try_concatenate(std::slice::from_ref(&tetrahedron)).unwrap();
    assert_eq!(&*joined.positions, &positions[..]);
    assert_eq!(&*joined.triangles, &triangles[..]);
}

/// Refuse the first polygon box reservation, inspect the original cause,
/// then retry the same hierarchy build and query its original mesh.
#[test]
fn polygon_hierarchy_reservation_can_be_retried() {
    use hypermesh::{
        ApproxBounds, ExactBvh, HypermeshError, MeshCertainty, MeshContext, Point3,
        PredicatePolicy, convex_triangle,
    };
    let strict = MeshContext::new(PredicatePolicy::STRICT);
    let point = |x: i64, y: i64| Point3::new(x.into(), y.into(), 0.into());
    let polygons = [
        convex_triangle(&strict, &point(0, 0), &point(1, 0), &point(0, 1), 0, 0)
            .unwrap()
            .value,
    ];
    REFUSE_NEXT.set(true);
    let failure = ExactBvh::build(&strict, &polygons).unwrap_err();
    assert!(matches!(
        failure,
        HypermeshError::ReservationFailed {
            operation: "polygon hierarchy primitive boxes",
            ..
        }
    ));
    assert!(std::error::Error::source(&failure).is_some());
    assert_eq!(
        ValidationError::from(failure).kind(),
        ValidationErrorKind::ResourceUnavailable
    );
    let tree = ExactBvh::build(&strict, &polygons).unwrap().value;
    let mut hits = Vec::new();
    let result = tree
        .query_bounds(&strict, &ApproxBounds::new(point(0, 0), point(0, 0)), |i| {
            hits.push(i)
        })
        .unwrap();
    assert_eq!(hits, [0]);
    assert_eq!(result.certainty, MeshCertainty::Certified);
}
