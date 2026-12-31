//! Selected edge parameter shared by collection and similarity replay.

use hyperbrep::{Curve3, CurveParameterLocation, Parameter, Point3, Real};

/// Select the only zero of 32t⁵ − 2t − 1 on the unit chart. The
/// Bernstein controls have one sign change and the endpoints have
/// opposite signs. The root lies beyond every later split (at most
/// 17/32) and below 3/4. Require the selected form without a scalar view.
pub(super) fn parameter() -> Parameter {
    let curve = Curve3::rational_bezier(
        [-5, -7, -9, -11, -13, 145]
            .map(|n| Point3::new((Real::from(n) / Real::from(5)).unwrap(), 0.into(), 0.into()))
            .to_vec(),
        vec![Real::one(); 6],
    )
    .unwrap();
    let CurveParameterLocation::Parameters(mut roots) =
        curve.parameters_of(Point3::origin()).unwrap()
    else {
        panic!("expected one isolated quintic root")
    };
    assert_eq!(roots.len(), 1);
    let root = roots.pop().unwrap();
    assert!(root.try_real().is_none());
    let bound = |n: i32, d: i32| Parameter::from((Real::from(n) / Real::from(d)).unwrap());
    assert!(root.compare(&bound(17, 32)).unwrap().is_gt());
    assert!(root.compare(&bound(3, 4)).unwrap().is_lt());
    root
}
