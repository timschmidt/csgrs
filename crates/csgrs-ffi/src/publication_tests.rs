//! One-shot failures at the point where Rust transfers ownership to C.

use super::*;
use std::{alloc::Layout, mem::MaybeUninit};
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;
use test_allocation::{refuse, try_refuse};

/// Check both the public status and the single-owner cause. An earlier
/// table refusal would have a different element count.
fn refused_owner(status: CsgrsStatus) {
    assert_eq!(status, CsgrsStatus::ResourceUnavailable);
    let text = unsafe { CStr::from_ptr(csgrs_last_error_message()) };
    assert!(
        text.to_str().unwrap().contains("buffer for 1 elements"),
        "{text:?}"
    );
}

/// Refusal must preserve the prior pointer. A retry can initialize fresh
/// storage without reading a previous handle.
fn check_handle<T>(
    create: impl Fn(*mut *mut T) -> CsgrsStatus,
    free: unsafe extern "C" fn(*mut T),
) {
    let mut out = ptr::dangling_mut();
    refused_owner(refuse(Some(Layout::new::<T>()), 0, || create(&mut out)));
    assert_eq!(out, ptr::dangling_mut());
    let mut slot = MaybeUninit::uninit();
    assert_eq!(create(slot.as_mut_ptr()), CsgrsStatus::Ok);
    let handle = unsafe { slot.assume_init() };
    assert!(!handle.is_null());
    unsafe { free(handle) };
}

/// Exercise all three opaque owners through exported constructors and a
/// derived mesh. The source remains independently owned across both calls.
#[test]
fn opaque_handles_transfer_only_after_allocation() {
    let one = CsgrsReal { inner: Real::one() };
    unsafe {
        check_handle(|out| csgrs_real_zero(out), csgrs_real_free);
        check_handle(
            |out| csgrs_curve_region_f64_square(0.0, out),
            csgrs_curve_region_free,
        );
        let mut mesh = ptr::null_mut();
        assert_eq!(
            csgrs_triangle_mesh_real_cube(&one, &mut mesh),
            CsgrsStatus::Ok
        );
        check_handle(
            |out| csgrs_triangle_mesh_real_inverse(mesh, out),
            csgrs_triangle_mesh_free,
        );
        csgrs_triangle_mesh_free(mesh);
    }
}

/// Warm native caches before targeting the last scalar of each output.
/// Reject null slots before acquiring any owners. Successful retries must
/// still export eight positions, twelve faces and 36 graphics corners.
#[test]
fn mesh_exports_leave_no_partial_descriptor() {
    let one = CsgrsReal { inner: Real::one() };
    let layout = Some(Layout::new::<CsgrsReal>());
    let mut mesh = ptr::null_mut();
    unsafe {
        assert_eq!(
            csgrs_triangle_mesh_real_cube(&one, &mut mesh),
            CsgrsStatus::Ok
        );
        let bounds = |out| csgrs_triangle_mesh_real_bounding_box(mesh, out);
        let indexed = |out| csgrs_triangle_mesh_real_vertices_and_indices(mesh, out);
        let graphics = |out| csgrs_triangle_mesh_real_graphics_mesh(mesh, out);
        let export = || {
            let mut b = MaybeUninit::uninit();
            assert_eq!(bounds(b.as_mut_ptr()), CsgrsStatus::Ok);
            csgrs_aabb3_real_free_values(b.assume_init());
            let mut i = MaybeUninit::uninit();
            assert_eq!(indexed(i.as_mut_ptr()), CsgrsStatus::Ok);
            let i = i.assume_init();
            assert_eq!((i.vertex_len, i.index_len), (8, 12));
            csgrs_triangle_mesh_buffers_real_free(i);
            let mut g = MaybeUninit::uninit();
            assert_eq!(graphics(g.as_mut_ptr()), CsgrsStatus::Ok);
            let g = g.assume_init();
            assert_eq!((g.vertex_len, g.index_len), (36, 36));
            csgrs_graphics_mesh_real_free(g);
        };
        export();
        assert_eq!(
            try_refuse(layout, 0, || indexed(ptr::null_mut())),
            (CsgrsStatus::NullPointer, None)
        );
        assert_eq!(
            try_refuse(layout, 0, || graphics(ptr::null_mut())),
            (CsgrsStatus::NullPointer, None)
        );
        let v = CsgrsVec3Real {
            x: ptr::null_mut(),
            y: ptr::null_mut(),
            z: ptr::null_mut(),
        };
        let sentinel = CsgrsAabb3Real { mins: v, maxs: v };
        let mut b = sentinel;
        for skip in 0..6 {
            refused_owner(refuse(layout, skip, || bounds(&mut b)));
            assert_eq!(b, sentinel);
        }
        let mut i = CsgrsTriangleMeshBuffersReal::new(ptr::null_mut(), 1, ptr::null_mut(), 2);
        refused_owner(refuse(layout, 23, || indexed(&mut i)));
        assert!(i.vertices.is_null() && i.indices.is_null());
        assert_eq!((i.vertex_len, i.index_len), (1, 2));
        let mut g = CsgrsGraphicsMeshReal::new(ptr::null_mut(), 3, ptr::null_mut(), 4);
        refused_owner(refuse(layout, 215, || graphics(&mut g)));
        assert!(g.vertices.is_null() && g.indices.is_null());
        assert_eq!((g.vertex_len, g.index_len), (3, 4));
        export();
        csgrs_triangle_mesh_free(mesh);
    }
}

/// Refuse a Y coordinate after complete XY pairs. No points or ring
/// offsets may escape. Retry must publish both final offset sentinels.
#[test]
fn profile_scalar_refusal_preserves_all_six_fields() {
    let one = CsgrsReal { inner: Real::one() };
    let mut region = ptr::null_mut();
    unsafe {
        assert_eq!(
            csgrs_curve_region_real_square(&one, &mut region),
            CsgrsStatus::Ok
        );
        let export = |out| csgrs_curve_region_real_region_profiles(region, out);
        let mut p = CsgrsRegionProfilesReal::new(
            ptr::null_mut(),
            1,
            ptr::null_mut(),
            2,
            ptr::null_mut(),
            3,
        );
        refused_owner(refuse(Some(Layout::new::<CsgrsReal>()), 5, || export(&mut p)));
        assert!(p.points.is_null() && p.ring_offsets.is_null() && p.region_offsets.is_null());
        assert_eq!(
            (p.point_len, p.ring_offset_len, p.region_offset_len),
            (1, 2, 3)
        );
        assert_eq!(export(&mut p), CsgrsStatus::Ok);
        assert_eq!((p.ring_offset_len, p.region_offset_len), (2, 2));
        assert_eq!(*p.ring_offsets.add(1), p.point_len);
        assert_eq!(*p.region_offsets.add(1), 1);
        csgrs_region_profiles_real_free(p);
        csgrs_curve_region_free(region);
    }
}

/// A refused message still returns the original status. Success resets
/// even the static fallback with no allocation. Preserve text after NULs.
#[test]
fn diagnostic_storage_is_optional() {
    unsafe {
        set_last_error("a\0b");
        assert_eq!(CStr::from_ptr(csgrs_last_error_message()), c"a\\0b");
        assert_eq!(
            refuse(None, 0, || ffi_status(|| Err(FfiError::NullPointer))),
            CsgrsStatus::NullPointer
        );
        assert_eq!(
            CStr::from_ptr(csgrs_last_error_message()),
            c"diagnostic storage unavailable"
        );
        assert_eq!(
            try_refuse(None, 0, || ffi_status(|| Ok(()))),
            (CsgrsStatus::Ok, None)
        );
        assert!(CStr::from_ptr(csgrs_last_error_message()).is_empty());
    }
}

/// Check the prefix destructor independently of the process allocator.
/// On unwind each staged row is released once. Publishing disarms it.
#[test]
fn completed_rows_have_exactly_one_owner() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// A distinct release counter takes the place of each nested owner.
    #[derive(Clone, Copy)]
    struct Row<'a>(
        /// Number of releases of this particular row.
        &'a AtomicUsize,
    );

    impl OutputRow for Row<'_> {
        /// Record each release, including any duplicate.
        unsafe fn release(self) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    let counts = [const { AtomicUsize::new(0) }; 3];
    let stage = || {
        let mut rows = Pending::new(4).unwrap();
        for count in &counts {
            // SAFETY: each row is fresh and the counters outlive the table.
            unsafe { rows.push(Row(count)) };
        }
        rows
    };
    let failed = catch_unwind(|| {
        let _pending = stage();
        panic!("fourth row failed");
    });
    assert!(failed.is_err());
    let published = stage().publish();
    assert!(counts.iter().all(|count| count.load(Ordering::Relaxed) == 1));
    for row in published {
        // SAFETY: the published rows have no remaining owner.
        unsafe { row.release() };
    }
    assert!(counts.iter().all(|count| count.load(Ordering::Relaxed) == 2));
}

/// The status preserves cancellation even if the primitive view is
/// already cached. A clear signal permits a retry on the same handle.
#[test]
fn interrupted_float_export_preserves_the_slot() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering::Relaxed},
    };
    let stop = Arc::new(AtomicBool::new(false));
    let mut value = CsgrsReal {
        inner: Real::from(9).sin(),
    };
    value.inner.abort(stop.clone());
    let mut out = 0.;
    let read = |out| unsafe { csgrs_real_to_f64(&value, out) };
    assert_eq!(read(&mut out), CsgrsStatus::Ok);
    let expected = out;
    stop.store(true, Relaxed);
    out = 17.;
    assert_eq!(read(&mut out), CsgrsStatus::ResourceExhausted);
    assert_eq!(out, 17.);
    assert!(
        unsafe { CStr::from_ptr(csgrs_last_error_message()) }
            .to_str()
            .unwrap()
            .contains("Cancelled")
    );
    stop.store(false, Relaxed);
    assert_eq!(read(&mut out), CsgrsStatus::Ok);
    assert_eq!(out, expected);
}
