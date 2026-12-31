//! Arithmetic contracts of mathbench's external adapters on fixed binary inputs.
//!
//! Compile the benchmark definitions directly. These cases distinguish import
//! precision from result precision and check exact dyadic fixture answers.
//! They establish neither a timing comparison nor an exact-geometry guarantee.

include!("../benches/mathbench/engines.rs");

/// A zero base distinguishes a full-width positive exponent from a truncated zero.
/// Minus one exercises parity all the way to the largest unsigned exponent.
/// The context used to invoke the operation must preserve the base's precision.
#[test]
fn mpfr_scalar_powers_accept_the_full_unsigned_exponent() {
    let inputs = gmp_engine::Ctx::new(128);
    let ops = gmp_engine::Ctx::new(64);
    let wide = 1_u64 << 32;
    for (base, exponent, expected) in [
        (2.0, 0, 1),
        (2.0, 5, 32),
        (0.0, wide, 0),
        (-1.0, wide, 1),
        (-1.0, wide + 1, -1),
        (-1.0, u64::MAX, -1),
    ] {
        let result = ops.powi(&inputs.f(base), exponent);
        assert_eq!(result, expected, "{base}^{exponent}");
        assert_eq!(result.prec(), 128);
    }
}

/// Pin the locked backends' different precision schedules on two scalar rows.
/// These bit counts describe storage and give no accuracy certificate.
#[test]
fn construction_precision_does_not_specify_every_result_precision() {
    let ctx = numerica_engine::Ctx::new(128);
    let x = ctx.f(128.0);
    assert_eq!(x.prec(), 128);
    assert_eq!(ctx.sqrt(&x).prec(), 129);
    assert_eq!(ctx.exp(&x).prec(), 121);

    let ctx = gmp_engine::Ctx::new(128);
    let x = ctx.f(128.0);
    assert_eq!(x.prec(), 128);
    assert_eq!(ctx.sqrt(&x).prec(), 128);
    assert_eq!(ctx.exp(&x).prec(), 128);
}

/// Check dyadic products against small integer answers in both floating adapters.
/// The last matrix row changes w. Dividing the other lanes by it would be wrong.
/// The triangular inputs have nonzero pivots and exactly representable inverses.
#[test]
fn floating_composites_keep_column_order_and_all_four_lanes() {
    /// Exercise each adapter directly with identical binary64 fixtures.
    macro_rules! check_products {
        ($engine:ident) => {{
            use $engine::{Complex, Ctx, Mat3, Mat4, Vec3, Vec4};

            let ctx = Ctx::new(128);
            let a = Mat3::new(&ctx, [[1., 2., 0.], [0., 2., 1.], [0., 0., -1.]]);
            let x = Vec3::new(&ctx, 3., 4., 5.);
            let y = a.transform_vec3(&x, &ctx);
            assert_eq!([y.x, y.y, y.z], [11., 13., -5.].map(|v| ctx.f(v)));
            assert_eq!(a.determinant(&ctx), ctx.f(-2.));
            assert_eq!(
                a.inverse(&ctx).m,
                [[1., -1., -1.], [0., 0.5, 0.5], [0., 0., -1.],].map(|row| row.map(|v| ctx.f(v)))
            );

            let b = Mat4::new(
                &ctx,
                [
                    [2., 0., 0., 1.],
                    [0., 1., 0., 2.],
                    [0., 0., -1., 3.],
                    [0., 0., 0., 4.],
                ],
            );
            let v = Vec4::new(&ctx, 1., 2., 3., 2.);
            assert_eq!(v.dot(&v, &ctx), ctx.f(18.));
            let w = b.transform_vec4(&v, &ctx);
            assert_eq!([w.x, w.y, w.z, w.w], [4., 6., 3., 8.].map(|v| ctx.f(v)));
            assert_eq!(b.determinant(&ctx), ctx.f(-8.));
            assert_eq!(
                b.inverse(&ctx).m,
                [
                    [0.5, 0., 0., -0.125],
                    [0., 1., 0., -0.5],
                    [0., 0., -1., 0.75],
                    [0., 0., 0., 0.25],
                ]
                .map(|row| row.map(|v| ctx.f(v)))
            );

            let z = Complex::new(&ctx, 3., 4.).powi(2, &ctx);
            assert_eq!([z.re, z.im], [ctx.f(-7.), ctx.f(24.)]);
        }};
    }

    check_products!(numerica_engine);
    check_products!(gmp_engine);
}
