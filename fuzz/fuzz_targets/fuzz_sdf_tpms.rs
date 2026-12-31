//! Decode bounded binary64 inputs for two sphere samplers, three TPMS
//! families and a constant field. The constant case must produce the empty
//! sampled mesh for valid dimensions and a typed rejection at resolution one.
//! Other families check the row indices of each successful mesh.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use csgrs::solid;
use hyperlattice::{Point3, Real};
use hyperlimit::Point3 as HPoint3;
use hyperlimit::PredicatePolicy;
use hypersdf::SdfExpr;
use libfuzzer_sys::fuzz_target;

use csgrs_fuzz::{
    assert_mesh_rows,
    input::{decode_real, real},
};

/// Apply the strict maximum of two decoded rational values to bound the period.
fn at_least(value: Real, minimum: f64) -> Real {
    let minimum = real(minimum);
    hyperlimit::real_max(&value, &minimum, PredicatePolicy::STRICT)
        .value()
        .cloned()
        .expect("decoded rationals have decidable order")
}

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 4 {
        return;
    }

    let mut idx = 0usize;
    let tag = bytes[idx] % 6;
    idx += 1;
    let res = (bytes[idx % bytes.len()] as usize % 10) + 1;
    idx += 1;
    let period = at_least(decode_real(bytes, &mut idx, 100.0).abs(), 0.001);
    let iso = decode_real(bytes, &mut idx, 100.0);
    let base = solid::cube(real(2.0)).expect("valid primitive fixture");

    let mesh = match tag {
        0 => solid::sdf(
            |p: &Point3| {
                p.to_vector().magnitude().expect("rational grid distance") - real(0.5)
            },
            (res, res, res),
            Point3::new(real(-1.0), real(-1.0), real(-1.0)),
            Point3::new(real(1.0), real(1.0), real(1.0)),
            iso,
        ),
        1 => {
            let center = HPoint3::new(Real::zero(), Real::zero(), Real::zero());
            let max_radius_squared = real(10.0);
            let radius_squared =
                hyperlimit::real_min(&period, &max_radius_squared, PredicatePolicy::STRICT)
                    .value()
                    .cloned()
                    .expect("decoded rationals have decidable order");
            solid::sdf_expr(
                SdfExpr::sphere(center, radius_squared),
                (res, res, res),
                Point3::new(real(-1.0), real(-1.0), real(-1.0)),
                Point3::new(real(1.0), real(1.0), real(1.0)),
                iso,
            )
        },
        2 => solid::gyroid(&base, res, period, iso),
        3 => solid::schwarz_p(&base, res, period, iso),
        4 => solid::schwarz_d(&base, res, period, iso),
        _ => {
            let sign = if bytes[idx % bytes.len()] & 1 == 0 {
                Real::one()
            } else {
                -Real::one()
            };
            solid::sdf(
                |_| sign.clone() * real(1.0e-50),
                (res, res, res),
                Point3::new(real(-1.0), real(-1.0), real(-1.0)),
                Point3::new(real(1.0), real(1.0), real(1.0)),
                Real::zero(),
            )
        },
    };

    if tag == 5 {
        if res == 1 {
            assert!(matches!(
                mesh,
                Err(csgrs::errors::ValidationError::InvalidResolution {
                    name: "x resolution",
                    min: 2,
                    actual: 1
                })
            ));
        } else {
            let mesh = mesh.expect("a uniform finite grid must complete");
            assert_mesh_rows(&mesh);
            assert!(mesh.positions.is_empty() && mesh.triangles.is_empty());
            assert!(mesh.construction_evidence().source_sampled());
        }
        return;
    }
    let mesh = match mesh {
        Ok(mesh) => mesh,
        Err(_) => return,
    };
    assert_mesh_rows(&mesh);
});
