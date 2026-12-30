//! Test refusal and retry at the ABI and exact-coordinate polygon buffers.
//! Profile export must validate its destination before allocating owned arrays.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;
use csgrs_ffi::{
    CsgrsRegionProfilesF64, CsgrsStatus, CsgrsVec2F64, csgrs_curve_region_free,
    csgrs_region_profiles_f64_free,
};
use std::{alloc::Layout, ffi::c_void, ptr};

unsafe extern "C" {
    /// Construct a zero-width square for the empty projection control.
    fn csgrs_curve_region_f64_square(width: f64, out: *mut *mut c_void) -> CsgrsStatus;
    /// Project a live borrowed region to three caller-owned arrays on success.
    fn csgrs_curve_region_f64_region_profiles(
        source: *const c_void,
        out: *mut CsgrsRegionProfilesF64,
    ) -> CsgrsStatus;

    /// Import a borrowed array and transfer an opaque handle only on success.
    /// Use the public C signature because the Rust export names a private family.
    fn csgrs_curve_region_f64_polygon(
        points: *const CsgrsVec2F64,
        len: usize,
        out: *mut *mut c_void,
    ) -> CsgrsStatus;
}

/// Either input table can be refused. Neither failure may write the output
/// slot, and retry with the original four vertices must publish a region.
#[test]
fn polygon_import_recovers_after_either_reservation() {
    let points = [(0., 0.), (2., 0.), (2., 2.), (0., 2.)].map(|(x, y)| CsgrsVec2F64 { x, y });
    for layout in [
        Layout::array::<[f64; 2]>(4).unwrap(),
        Layout::array::<[hyperreal::Real; 2]>(4).unwrap(),
    ] {
        let sentinel = ptr::dangling_mut();
        let mut out = sentinel;
        let build = |slot: &mut *mut c_void| unsafe {
            csgrs_curve_region_f64_polygon(points.as_ptr(), points.len(), slot)
        };
        let status = test_allocation::refuse(Some(layout), 0, || build(&mut out));
        assert_eq!(status, CsgrsStatus::ResourceUnavailable);
        assert_eq!(out, sentinel);
        assert_eq!(build(&mut out), CsgrsStatus::Ok);
        assert!(!out.is_null());
        assert_ne!(out, sentinel);
        unsafe { csgrs_curve_region_free(out.cast()) };
    }
}

/// An empty region has exactly two one-word offset tables. Null output
/// must allocate neither. A refusal must leave all six fields untouched.
/// A successful retry transfers both zero sentinels to the caller.
#[test]
fn profile_destinations_and_sentinels_are_atomic() {
    let mut empty = ptr::null_mut();
    assert_eq!(
        unsafe { csgrs_curve_region_f64_square(0., &mut empty) },
        CsgrsStatus::Ok
    );
    let layout = Some(Layout::new::<usize>());
    let query = |out| unsafe { csgrs_curve_region_f64_region_profiles(empty, out) };
    let (status, refused) = test_allocation::try_refuse(layout, 0, || query(ptr::null_mut()));
    assert_eq!(status, CsgrsStatus::NullPointer);
    assert!(refused.is_none());
    for skip in [0, 1] {
        let mut out = CsgrsRegionProfilesF64 {
            points: ptr::null_mut(),
            point_len: 7,
            ring_offsets: ptr::null_mut(),
            ring_offset_len: 8,
            region_offsets: ptr::null_mut(),
            region_offset_len: 9,
        };
        let status = test_allocation::refuse(layout, skip, || query(&mut out));
        assert_eq!(status, CsgrsStatus::ResourceUnavailable);
        assert!(
            out.points.is_null() && out.ring_offsets.is_null() && out.region_offsets.is_null()
        );
        assert_eq!(
            (out.point_len, out.ring_offset_len, out.region_offset_len),
            (7, 8, 9)
        );
        assert_eq!(query(&mut out), CsgrsStatus::Ok);
        assert_eq!(
            (out.point_len, out.ring_offset_len, out.region_offset_len),
            (0, 1, 1)
        );
        assert!(!out.ring_offsets.is_null() && !out.region_offsets.is_null());
        unsafe {
            assert_eq!((*out.ring_offsets, *out.region_offsets), (0, 0));
            csgrs_region_profiles_f64_free(out);
        }
    }
    unsafe { csgrs_curve_region_free(empty.cast()) };
}
