//! Exercises all four regularized Booleans on pairs of axis-aligned rectangles.
//! At an integer query off both boundaries, result membership must satisfy the
//! operation's truth table. Each operation must complete even for a boundary query.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hypercurve::{
    BooleanOp, BulgeVertex2, Contour2, CurveRegion2, Point2, PredicatePolicy, Real,
    RegionPointLocation,
};
use libfuzzer_sys::fuzz_target;

/// Embeds an integer fixture coordinate or coefficient exactly into `Real`.
fn r(value: i32) -> Real {
    value.into()
}

/// Constructs a counterclockwise material rectangle with integer side lengths from 1 through 32.
fn rectangle(x: u8, y: u8, width: u8, height: u8) -> CurveRegion2 {
    let min_x = r(x as i32 - 128);
    let min_y = r(y as i32 - 128);
    let max_x = &min_x + r((width % 32) as i32 + 1);
    let max_y = &min_y + r((height % 32) as i32 + 1);
    let contour = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(Point2::new(min_x.clone(), min_y.clone()), Real::zero()),
        BulgeVertex2::new(Point2::new(max_x.clone(), min_y), Real::zero()),
        BulgeVertex2::new(Point2::new(max_x, max_y.clone()), Real::zero()),
        BulgeVertex2::new(Point2::new(min_x, max_y), Real::zero()),
    ])
    .expect("positive rectangle dimensions form a valid contour");
    CurveRegion2::try_from_native_material_contours(vec![contour])
        .expect("positive rectangle must promote exactly")
}

/// Applies the Boolean truth table to interior and exterior locations. A boundary
/// location on either operand leaves this membership oracle inapplicable.
fn boolean_membership(
    op: BooleanOp,
    first: RegionPointLocation,
    second: RegionPointLocation,
) -> Option<bool> {
    let first = match first {
        RegionPointLocation::Inside => true,
        RegionPointLocation::Outside => false,
        RegionPointLocation::Boundary => return None,
    };
    let second = match second {
        RegionPointLocation::Inside => true,
        RegionPointLocation::Outside => false,
        RegionPointLocation::Boundary => return None,
    };
    Some(match op {
        BooleanOp::Union => first || second,
        BooleanOp::Intersection => first && second,
        BooleanOp::Difference => first && !second,
        BooleanOp::Xor => first != second,
    })
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 10 {
        return;
    }

    let first = rectangle(data[0], data[1], data[2], data[3]);
    let second = rectangle(data[4], data[5], data[6], data[7]);
    let _policy = PredicatePolicy::STRICT;
    let query = hypercurve::CurvePoint2::from(Point2::new(
        r(data[8] as i32 - 128),
        r(data[9] as i32 - 128),
    ));
    // Rectangles with rational corners must always classify, and every
    // Boolean between them must complete with certified topology: an error
    // or blocker here is a completeness regression, not a skipped case.
    let decided_location = |region: &CurveRegion2| {
        region
            .classify_point(&query)
            .expect("rational rectangle classification must complete")
    };
    let first_location = decided_location(&first);
    let second_location = decided_location(&second);

    for op in [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::Xor,
    ] {
        let result = first
            .boolean_region(&second, op)
            .unwrap_or_else(|error| panic!("{op:?} of rectangles must complete: {error:?}"));
        if let Some(expected_inside) = boolean_membership(op, first_location, second_location) {
            assert_eq!(
                decided_location(&result),
                if expected_inside {
                    RegionPointLocation::Inside
                } else {
                    RegionPointLocation::Outside
                },
                "{op:?}"
            );
        }
    }

    assert_eq!(decided_location(&first), first_location);
});
