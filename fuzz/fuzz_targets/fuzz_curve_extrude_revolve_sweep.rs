//! Feed a positive rational rectangle to six solid constructors. The first
//! byte also selects the predicate policy, except for the strict loft.
//! A nonzero Z displacement must produce a certified prism. Zero Z must
//! fail even when the displacement has a nonzero in-plane component.
//! The two translated loft sections must also produce a nonempty prism.
//!
//! Revolution, 1–8 point sweeps and twisted extrusions may reject the
//! decoded parameters. Check successful meshes for closed edge pairing
//! without claiming that they are embedded or free of self-intersections.

#![no_main]

#[path = "support/curve_input.rs"]
/// Decode cyclic signed words and enforce positive fixture dimensions.
mod curve_input;
use curve_input::{at_least_tolerance, decode_real, real};

/// Strict validation for completed solid meshes.
mod support;

use csgrs::{GeometryCertainty, GeometryContext, curve, errors::ValidationError, solid};
use hyperlattice::{Point3, Real, Vector3};
use hyperlimit::PredicatePolicy;
use libfuzzer_sys::fuzz_target;

/// Limit rational twist and revolution angles to the inclusive fixture range.
fn clamp_real(value: Real, min: f64, max: f64) -> Real {
    let min = real(min);
    let max = real(max);
    let value = hyperlimit::real_max(&value, &min, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order");
    hyperlimit::real_min(&value, &max, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order")
}

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 4 {
        return;
    }
    let decode = |idx: &mut usize| decode_real(bytes, idx, 1000.0);
    let mut idx = 0usize;
    let width = at_least_tolerance(decode(&mut idx).abs());
    let height = at_least_tolerance(decode(&mut idx).abs());
    let region =
        curve::rectangle(width.clone(), height.clone()).expect("valid planar fixture");
    let context = if bytes[0] & 1 == 0 {
        GeometryContext::STRICT
    } else {
        GeometryContext::APPROXIMATE_512
    };
    let tag = bytes[idx % bytes.len()] % 6;
    idx += 1;
    let mesh = match tag {
        0 | 1 => {
            let (dx, dy) = if tag == 0 {
                (Real::zero(), Real::zero())
            } else {
                (decode(&mut idx), decode(&mut idx))
            };
            let dz = decode(&mut idx);
            let direction = Vector3::from_xyz(dx, dy, dz.clone());
            let result = if tag == 0 {
                curve::try_extrude(&region, dz.clone(), context)
            } else {
                curve::try_extrude_vector(&region, direction.clone(), context)
            };
            if dz == Real::zero() {
                assert_eq!(
                    result.unwrap_err(),
                    ValidationError::ZeroParameter {
                        name: "extrusion direction Z component",
                    }
                );
                return;
            }
            let outcome = result.expect("nonzero rectangular extrusion");
            assert_eq!(outcome.certainty, GeometryCertainty::Certified);
            for x in [Real::zero(), width] {
                for y in [Real::zero(), height.clone()] {
                    let corner = Point3::new(x.clone(), y, Real::zero());
                    assert!(outcome.value.positions.contains(&corner));
                    assert!(outcome.value.positions.contains(&(corner + &direction)));
                }
            }
            outcome.value
        },
        2 => {
            let angle = clamp_real(decode(&mut idx), -720.0, 720.0);
            let segments = (bytes[idx % bytes.len()] as usize % 16) + 2;
            let translated = region
                .transform_affine(
                    &Real::one(),
                    &Real::zero(),
                    &Real::zero(),
                    &Real::one(),
                    &width,
                    &Real::zero(),
                )
                .expect("rational translation away from the axis");
            let Ok(outcome) = curve::revolve(&translated, angle, segments, context) else {
                return;
            };
            outcome.value
        },
        3 => {
            let mut path = Vec::new();
            let count = (bytes[idx % bytes.len()] as usize % 8) + 1;
            idx += 1;
            for _ in 0..count {
                path.push(Point3::new(
                    decode(&mut idx),
                    decode(&mut idx),
                    decode(&mut idx),
                ));
            }
            let Ok(outcome) = curve::try_sweep(&region, &path, context) else {
                return;
            };
            outcome.value
        },
        4 => {
            let z = at_least_tolerance(decode(&mut idx).abs());
            let dx = decode(&mut idx);
            let dy = decode(&mut idx);
            let bottom = vec![
                Point3::origin(),
                Point3::new(width.clone(), Real::zero(), Real::zero()),
                Point3::new(width.clone(), height.clone(), Real::zero()),
                Point3::new(Real::zero(), height.clone(), Real::zero()),
            ];
            let top = bottom
                .iter()
                .map(|point| {
                    Point3::new(
                        point.x.clone() + dx.clone(),
                        point.y.clone() + dy.clone(),
                        z.clone(),
                    )
                })
                .collect::<Vec<_>>();
            solid::loft(&[bottom, top])
                .expect("parallel rectangular sections at distinct heights")
        },
        _ => {
            let extrusion_height = at_least_tolerance(decode(&mut idx).abs());
            let twist = clamp_real(decode(&mut idx), -720.0, 720.0);
            let scale = [
                at_least_tolerance(decode(&mut idx).abs()),
                at_least_tolerance(decode(&mut idx).abs()),
            ];
            let slices = usize::from(bytes[idx % bytes.len()] % 16) + 1;
            let Ok(outcome) = curve::extrude_twisted(
                &region,
                extrusion_height,
                twist,
                scale,
                slices,
                context,
            ) else {
                return;
            };
            outcome.value
        },
    };

    if matches!(tag, 0 | 1 | 4) {
        assert!(!mesh.triangles.is_empty());
    }
    support::validate_triangle_mesh(&mesh, true);
});
