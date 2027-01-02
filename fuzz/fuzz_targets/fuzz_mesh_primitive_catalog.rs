//! Use the first byte modulo 15 to choose a solid and its low bit to
//! select strict or 512-bit predicates for the four context-aware cases.
//! Inputs shorter than four bytes skip the case. Decode three cyclic
//! scalars bounded by ±1,000 and counts of 1–24 segments or teeth.
//! Invalid dimensions and coarse tessellations can fail. Check receipts
//! where available, triangle geometry on success and closed edge pairing
//! only for nonempty output. Sampling can still limit source fidelity.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use csgrs::{GeometryContext, solid};
use csgrs_fuzz::input::{at_least_tolerance, decode_real, real};
use hyperlattice::{Point3, Vector3};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 4 {
        return;
    }

    let mut idx = 0usize;
    let tag = bytes[idx] % 15;
    idx += 1;
    let a = decode_real(bytes, &mut idx, 1000.0);
    let b = decode_real(bytes, &mut idx, 1000.0);
    let c = decode_real(bytes, &mut idx, 1000.0);
    let segments = (bytes[idx % bytes.len()] as usize % 24) + 1;
    idx += 1;
    let teeth = (bytes[idx % bytes.len()] as usize % 24) + 1;
    let positive_b = at_least_tolerance(b.abs());
    let context = if bytes[0] & 1 == 0 {
        GeometryContext::STRICT
    } else {
        GeometryContext::APPROXIMATE_512
    };
    let session = csgrs::Csg::new(context);

    let mesh = match tag {
        0 => solid::cuboid(a, b, c).ok(),
        1 => solid::cube(at_least_tolerance(a.abs())).ok(),
        2 => solid::sphere(at_least_tolerance(a.abs()), segments, segments).ok(),
        3 => solid::cylinder(a, b, segments).ok(),
        4 => solid::frustum(a, b, c, segments).ok(),
        5 => solid::frustum_between(
            Point3::origin(),
            Point3::new(a.clone(), b.clone(), c),
            a,
            b,
            segments,
        )
        .ok(),
        6 => solid::ellipsoid(a, b, c, segments, segments).ok(),
        7 => solid::arrow(Point3::origin(), Vector3::from_xyz(a, b, c), segments, false).ok(),
        8 => solid::octahedron(a).ok(),
        9 => solid::icosahedron(a).ok(),
        10 => solid::torus(a, b, segments, segments).ok(),
        11 => solid::teardrop_cylinder(a, b, c, segments, context)
            .map(|outcome| csgrs_fuzz::checked_mesh(outcome, &session))
            .ok(),
        12 => solid::spur_gear_involute(
            a,
            teeth,
            b.clone(),
            c.clone(),
            real(0.01) * b,
            segments,
            c,
            context,
        )
        .map(|outcome| csgrs_fuzz::checked_mesh(outcome, &session))
        .ok(),
        13 => solid::spur_gear_cycloid(a, teeth, positive_b, b, segments, c, context)
            .map(|outcome| csgrs_fuzz::checked_mesh(outcome, &session))
            .ok(),
        _ => solid::helical_involute_gear(
            a,
            teeth,
            b.clone(),
            c.clone(),
            real(0.01) * b.clone(),
            segments,
            c,
            b,
            segments,
            context,
        )
        .map(|outcome| csgrs_fuzz::checked_mesh(outcome, &session))
        .ok(),
    };

    if let Some(mesh) = mesh {
        csgrs_fuzz::validate_triangle_mesh(&mesh, true);
    }
});
