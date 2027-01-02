//! Closes split quadratics with straight chords and queries admitted even–odd
//! regions for up to eight complete eight-byte blocks. Require material and
//! hole roles for two nested counterclockwise squares. Up to four nine-byte
//! blocks also exercise area contributions with middle weight 1 through 31.
//! Inputs shorter than eight bytes return. Generated splits, paths and area
//! queries may fail without failing the fixed nested-square check.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

mod support;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Classification, Curve2, CurvePath2, CurvePoint2, CurveRegion2,
    CurveRegionLoopRole, LineSeg2, Point2, PredicatePolicy, QuadraticBezier2,
    RationalQuadraticBezier2, Real,
};
use libfuzzer_sys::fuzz_target;

/// Maps a byte to an exact signed coordinate or coefficient between −128 and 127.
fn real_from_byte(byte: u8) -> Real {
    Real::from(byte as i32 - 128)
}

/// Chooses one of the seventeen exact sixteenths in the closed unit interval.
fn unit_from_byte(byte: u8) -> Real {
    (Real::from((byte % 17) as i32) / Real::from(16_i32)).unwrap()
}

/// Builds an exact ratio with a nonzero integer denominator for bounds and vertices.
fn rational(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Builds a planar control or vertex from two byte coordinates centered at 128.
fn point(x: u8, y: u8) -> Point2 {
    Point2::new(real_from_byte(x), real_from_byte(y))
}

/// Selects the positive root of `2t² − 1` in `[2/3, 3/4]` when isolation succeeds.
fn algebraic_sqrt_half(policy: &PredicatePolicy) -> Option<BezierParameter2> {
    let polynomial = match support::under_classified_result(policy, || {
        BezierParameterPolynomial::try_new_power_basis(vec![
            Real::from(-1_i32),
            Real::from(0_i32),
            Real::from(2_i32),
        ])
    })
    .ok()?
    {
        Classification::Decided(polynomial) => polynomial,
        Classification::Uncertain(_) => return None,
    };
    let interval = match support::under_classified_result(policy, || {
        BezierParameterInterval::try_new(rational(2, 3), rational(3, 4))
    })
    .ok()?
    {
        Classification::Decided(interval) => interval,
        Classification::Uncertain(_) => return None,
    };
    let parameter = match support::under_classified_result(policy, || {
        BezierAlgebraicParameter2::try_isolate(polynomial, interval)
    })
    .ok()?
    {
        Classification::Decided(parameter) => parameter,
        Classification::Uncertain(_) => return None,
    };
    Some(BezierParameter2::Algebraic(parameter))
}

/// Selects the positive root of `8t² − 1` in `[1/3, 2/5]` when isolation succeeds.
fn algebraic_sqrt_eighth(policy: &PredicatePolicy) -> Option<BezierParameter2> {
    let polynomial = match support::under_classified_result(policy, || {
        BezierParameterPolynomial::try_new_power_basis(vec![
            Real::from(-1_i32),
            Real::from(0_i32),
            Real::from(8_i32),
        ])
    })
    .ok()?
    {
        Classification::Decided(polynomial) => polynomial,
        Classification::Uncertain(_) => return None,
    };
    let interval = match support::under_classified_result(policy, || {
        BezierParameterInterval::try_new(rational(1, 3), rational(2, 5))
    })
    .ok()?
    {
        Classification::Decided(interval) => interval,
        Classification::Uncertain(_) => return None,
    };
    let parameter = match support::under_classified_result(policy, || {
        BezierAlgebraicParameter2::try_isolate(polynomial, interval)
    })
    .ok()?
    {
        Classification::Decided(parameter) => parameter,
        Classification::Uncertain(_) => return None,
    };
    Some(BezierParameter2::Algebraic(parameter))
}

/// Build one counterclockwise square with exact represented chords.
/// The fixed positive half-widths give four distinct connected corners.
fn square(radius: i32) -> CurvePath2 {
    let corner = |index: usize| {
        let (x, y) = [
            (-radius, -radius),
            (radius, -radius),
            (radius, radius),
            (-radius, radius),
        ][index];
        CurvePoint2::from(Point2::new(rational(x, 1), rational(y, 1)))
    };
    let edges = (0..4)
        .map(|i| {
            Curve2::try_line(corner(i), corner((i + 1) % 4)).expect("nondegenerate square side")
        })
        .collect();
    CurvePath2::try_new(edges).expect("connected square")
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 8 {
        return;
    }

    let policy = PredicatePolicy::STRICT;
    for chunk in data.chunks(8).take(8) {
        if chunk.len() < 8 {
            break;
        }
        let (start, end) = (point(chunk[0], chunk[1]), point(chunk[4], chunk[5]));
        let curve = Curve2::try_from(QuadraticBezier2::new(
            start.clone(),
            point(chunk[2], chunk[3]),
            end.clone(),
        ))
        .unwrap();
        let mut cuts = Vec::new();
        if !matches!(chunk[6] % 17, 0 | 16) {
            cuts.push(BezierParameter2::Exact(unit_from_byte(chunk[6])));
        }
        cuts.extend(algebraic_sqrt_half(&policy));
        cuts.extend(algebraic_sqrt_eighth(&policy));
        for cut in cuts {
            let Ok(outcome) = support::under(&policy, || curve.split_at(cut.into())) else {
                continue;
            };
            let (head, tail) = outcome;
            let Ok(closing) = LineSeg2::try_new(end.clone(), start.clone()) else {
                continue;
            };
            let Ok(path) = CurvePath2::try_new(vec![head, tail, closing.try_into().unwrap()])
            else {
                continue;
            };
            if let Ok(region) = CurveRegion2::try_from_boundary_paths(
                std::slice::from_ref(&path),
                hypercurve::FillRule::EvenOdd,
            ) {
                let _ = region.signed_area();
                let _ = region.loop_roles();
                let _ = region.bounds();
            }
        }
    }
    let roles = support::certified_under(&policy, || {
        CurveRegion2::try_from_boundary_paths(
            &[square(3), square(1)],
            hypercurve::FillRule::EvenOdd,
        )?
        .loop_roles()
    })
    .expect("nested square roles must be certified");
    assert_eq!(
        roles,
        [CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole]
    );

    for chunk in data.chunks(9).take(4) {
        if chunk.len() < 9 {
            break;
        }
        let weight = Real::from((chunk[8] % 31) as i32 + 1);
        if let Ok(conic) = RationalQuadraticBezier2::try_unit_end_weights(
            point(chunk[0], chunk[1]),
            point(chunk[2], chunk[3]),
            point(chunk[4], chunk[5]),
            weight,
        ) {
            let _ = conic.signed_area_contribution();
        }
    }
});
