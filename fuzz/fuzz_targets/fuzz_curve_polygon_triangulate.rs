//! Exercise strict triangulation of a single polygon with 1–64 input points.
//! The first byte selects the count. Short inputs wrap through the whole
//! buffer, including that byte, so repeated and collapsed edges are common.
//! Construction can fail. Admitted empty regions must yield empty buffers.
//! Meshing nonempty input can fail. On success check
//! the predicate receipt, triangle geometry and exact embedding in the XY
//! plane. These checks alone cannot establish coverage of the filled region.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use csgrs_fuzz::input::polygon_coordinate;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 2 {
        return;
    }
    let mut idx = 1usize;
    let point_count = (bytes[0] as usize % 64) + 1;
    let mut points = Vec::with_capacity(point_count);
    for _ in 0..point_count {
        let x = polygon_coordinate(bytes, &mut idx);
        let y = polygon_coordinate(bytes, &mut idx);
        points.push([x, y]);
    }

    let Ok(region) = csgrs::curve::polygon(&points, csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
    else {
        return;
    };
    csgrs_fuzz::profile::check_triangulation(&region, &csgrs::Csg::strict());
});
