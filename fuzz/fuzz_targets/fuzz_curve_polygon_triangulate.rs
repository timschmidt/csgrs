//! Exercise strict triangulation of a single polygon with 1–64 input points.
//! The first byte selects the count. Short inputs wrap through the whole
//! buffer, including that byte, so repeated and collapsed edges are common.
//! Construction and triangulation may reject the input. On success check
//! the predicate receipt, triangle geometry and exact embedding in the XY
//! plane. These checks alone cannot establish coverage of the filled region.

#![no_main]

/// Shared index, coordinate and triangle checks for an open surface.
mod support;

use hyperlattice::Real;
use libfuzzer_sys::fuzz_target;

/// Preserve the decoded finite binary value exactly, including any rounding
/// that occurred while scaling the signed integer.
fn real(value: f64) -> Real {
    Real::try_from(value).expect("fuzz decoder clamps to finite values")
}

/// Read eight cyclic bytes from a nonempty input as a little-endian signed
/// coordinate in billionths, clamped after conversion to ±1,000,000.
fn decode_real(bytes: &[u8], idx: &mut usize) -> Real {
    let mut raw = [0u8; 8];
    for slot in &mut raw {
        *slot = bytes[*idx % bytes.len()];
        *idx += 1;
    }
    let value = i64::from_le_bytes(raw) as f64 / 1.0e9;
    real(value.clamp(-1.0e6, 1.0e6))
}

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 2 {
        return;
    }
    let mut idx = 1usize;
    let point_count = (bytes[0] as usize % 64) + 1;
    let mut points = Vec::with_capacity(point_count);
    for _ in 0..point_count {
        let x = decode_real(bytes, &mut idx);
        let y = decode_real(bytes, &mut idx);
        points.push([x, y]);
    }

    let Ok(region) = csgrs::curve::polygon(&points) else {
        return;
    };
    let Ok(mesh) = csgrs::curve::try_triangulate(&region, csgrs::GeometryContext::STRICT)
    else {
        return;
    };
    assert_eq!(mesh.certainty, csgrs::GeometryCertainty::Certified);
    support::validate_triangle_mesh(&mesh.value, false);
    for point in mesh.value.positions.iter() {
        assert_eq!(point.z, Real::zero());
    }
});
