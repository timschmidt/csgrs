//! Benchmark selected public numeric operations beside Rug GMP/MPFR expressions.
//!
//! The eight groups mix several output contracts. Most `Real` rows construct an
//! exact result without requesting its numeric evaluation, whereas their MPFR
//! partners compute rounded points, usually at 128 significand bits. Computable
//! rows request scaled integers at absolute binary precision -128. Selected
//! elliptic/inverse rows force native rational enclosures and compare against
//! rounded reference points before timing; their references use 128, 256 or
//! 1024 working bits. These distinctions prevent a general same-contract speed ratio.
//!
//! Rational addition, subtraction, multiplication, division and negation materialize
//! owned results in both backends. The finite binary64 rows check exact conversion
//! or compute outward bounds. Numerical regressions exercise the rounded elementary
//! and lower-tail reference formulas used by the timed rows.
//!
//! Native-only rows cover canonical mixed-fraction parsing, transient
//! arithmetic and certified fixed decimal output. Each checks a known
//! answer before timing. GMP and MPFR have no matching input grammar,
//! thread-local retention policy or enclosure failure contract.
//!
//! All timing uses ordinary Criterion iteration, including clones/constructions
//! spelled inside closures. Primitive integer rows retain vector capacity across
//! calls and replace their contents. Other outputs are dropped within each
//! iteration. Prepared sources and constants can retain caches. Most results
//! are black-boxed without an equivalence check. Unwraps can panic,
//! rounded helpers lack typed failure or convergence guarantees, and
//! precision alone cannot bound total resource use.
//! No explicit MPFR cache-cleanup hook is installed by this runner.
//!
//! After the last group, the report writer checks its command-line and environment
//! guards before updating the Markdown report. Criterion then prints its final summary.
use criterion::{BenchmarkGroup, BenchmarkId, Criterion, black_box};
use hyperreal::{Computable, Rational, Real, TransientArithmetic};
use num::One;
use num::bigint::{BigInt, BigUint};
use rug::{Float, Integer, Rational as GmpRational, float::Constant, integer::Order, ops::Pow};

/// GMP rational predicates and rounded MPFR reference points shared with the numerical regressions.
#[path = "support/gmp_reference.rs"]
mod gmp_reference;
use gmp_reference::{
    GMP_PRECISION, gmp_checked_div, gmp_cosc, gmp_float_exact_f64, gmp_normal_inverse_mills,
    gmp_rational_exact_f64, gmp_rational_f64_enclosure, gmp_rational_is_perfect_power,
    gmp_regularized_beta_integer, gmp_sinc_pi, gmp_sqrt_two, gmp_standard_normal_cdf,
    gmp_standard_normal_pdf, gmp_write_primitive_ratio,
};

/// Aggregate Criterion estimates through the shared report writer and its skip guards.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;

/// Reuse the independent rounded inverse-Legendre reference for evaluated elliptic rows.
#[path = "../tests/support/inverse_legendre_oracle.rs"]
mod inverse_legendre_oracle;
use inverse_legendre_oracle as inverse_oracle;
/// Reuse the rounded Jacobi reference triplet; these points are not certified enclosures.
#[path = "../tests/support/jacobi_oracle.rs"]
mod jacobi_oracle;
/// Reuse Legendre AGM/series references and exact adoption of their rounded binary values.
#[path = "../tests/support/legendre_oracle.rs"]
mod legendre_oracle;

/// Import the exact binary value of a finite f64 fixture into `Real`.
///
/// NaN/infinity panic. Decimal-looking literals such as 0.6 mean their binary64
/// values, not exact decimal fractions.
fn real(value: f64) -> Real {
    Real::try_from(value).expect("finite benchmark value")
}

/// Import a binary64 value into a 128-significand-bit MPFR point.
///
/// Finite f64 values fit exactly at this precision. Unlike `real`, this accepts
/// nonfinite values; later MPFR operations can propagate NaN/infinity.
fn gmp(value: f64) -> Float {
    Float::with_val(GMP_PRECISION, value)
}

/// Construct an exact word-sized signed ratio, panicking on a zero denominator.
fn rational(numerator: i64, denominator: u64) -> Rational {
    Rational::fraction(numerator, denominator).expect("nonzero benchmark denominator")
}

/// Construct a GMP rational from signed numerator and unsigned nonzero denominator.
///
/// A zero denominator is invalid and may panic; the fixture adds no validation.
fn gmp_rational(numerator: i64, denominator: u64) -> GmpRational {
    GmpRational::from((numerator, denominator))
}

/// Apply Hyperreal’s strict 5,000-bit extraction hint to the two GMP magnitudes.
#[inline]
fn gmp_small_for_square_extraction(value: &GmpRational) -> bool {
    value.numer().significant_bits() < 5_000 && value.denom().significant_bits() < 5_000
}

/// Register a unary exact-construction/rounded-point pair from one binary64 input.
///
/// Inputs are imported before timing. Each ordinary iteration clones the prepared
/// input, invokes its closure and drops the output. Hyperreal evaluation is only
/// whatever its closure requests; no common error bound or equality check is added.
/// Source/constant caches can be reused; input import panics if nonfinite on Real.
fn bench_real_unary<H, G>(
    group: &mut BenchmarkGroup<'_, criterion::measurement::WallTime>,
    name: &str,
    input: f64,
    hyperreal: H,
    gmp_mpfr: G,
) where
    H: Fn(Real) -> Real,
    G: Fn(Float) -> Float,
{
    let hyperreal_input = real(input);
    group.bench_function(BenchmarkId::new("hyperreal", name), |b| {
        b.iter(|| black_box(hyperreal(black_box(hyperreal_input.clone()))))
    });

    let gmp_input = gmp(input);
    group.bench_function(BenchmarkId::new("gmp_mpfr128", name), |b| {
        b.iter(|| black_box(gmp_mpfr(black_box(gmp_input.clone()))))
    });
}

/// Register binary closures on two pre-imported binary64 fixtures for both backends.
///
/// Cloning both operands, executing each closure and dropping its output are timed.
/// The Real closure may only construct an exact expression while MPFR computes a
/// rounded point. The helper performs no outcome/equivalence assertion or cache reset.
fn bench_real_binary<H, G>(
    group: &mut BenchmarkGroup<'_, criterion::measurement::WallTime>,
    name: &str,
    lhs: f64,
    rhs: f64,
    hyperreal: H,
    gmp_mpfr: G,
) where
    H: Fn(Real, Real) -> Real,
    G: Fn(Float, Float) -> Float,
{
    let hyperreal_lhs = real(lhs);
    let hyperreal_rhs = real(rhs);
    group.bench_function(BenchmarkId::new("hyperreal", name), |b| {
        b.iter(|| {
            black_box(hyperreal(
                black_box(hyperreal_lhs.clone()),
                black_box(hyperreal_rhs.clone()),
            ))
        })
    });

    let gmp_lhs = gmp(lhs);
    let gmp_rhs = gmp(rhs);
    group.bench_function(BenchmarkId::new("gmp_mpfr128", name), |b| {
        b.iter(|| {
            black_box(gmp_mpfr(
                black_box(gmp_lhs.clone()),
                black_box(gmp_rhs.clone()),
            ))
        })
    });
}

/// Register ternary closures on three pre-imported binary64 fixtures per backend.
///
/// Ordinary iterations include three input clones, closure work and output drops.
/// The helper does not force a common evaluated-output contract, validate results
/// or reset caches; mathematical domain checks belong to the supplied closures.
fn bench_real_ternary<H, G>(
    group: &mut BenchmarkGroup<'_, criterion::measurement::WallTime>,
    name: &str,
    inputs: [f64; 3],
    hyperreal: H,
    gmp_mpfr: G,
) where
    H: Fn(Real, Real, Real) -> Real,
    G: Fn(Float, Float, Float) -> Float,
{
    let hyperreal_inputs = inputs.map(real);
    group.bench_function(BenchmarkId::new("hyperreal", name), |b| {
        b.iter(|| {
            black_box(hyperreal(
                black_box(hyperreal_inputs[0].clone()),
                black_box(hyperreal_inputs[1].clone()),
                black_box(hyperreal_inputs[2].clone()),
            ))
        })
    });

    let gmp_inputs = inputs.map(gmp);
    group.bench_function(BenchmarkId::new("gmp_mpfr128", name), |b| {
        b.iter(|| {
            black_box(gmp_mpfr(
                black_box(gmp_inputs[0].clone()),
                black_box(gmp_inputs[1].clone()),
                black_box(gmp_inputs[2].clone()),
            ))
        })
    });
}

/// Evaluate the rounded standard-normal survival function as `erfc(x/sqrt(2))/2`.
///
/// The default-precision sqrt constant and input-precision arithmetic provide no
/// certified tail enclosure; nonfinite inputs are not rejected.
fn gmp_standard_normal_sf(x: Float) -> Float {
    let scaled = x / gmp_sqrt_two();
    scaled.erfc() / 2
}

/// Compute rounded `Gamma(a,x)/Gamma(a)` via MPFR's upper incomplete gamma.
///
/// The intended real probability domain is a>0 and x>=0. It is not checked here;
/// operations inherit the owned a precision, and invalid inputs can yield nonfinite
/// points without typed failure or a certified ratio bound.
fn gmp_regularized_gamma_q(a: Float, x: Float) -> Float {
    a.clone().gamma_inc(&x) / a.gamma()
}

/// Compute the lower regularized gamma point as default-precision `1-Q(a,x)`.
///
/// Domain validation and directed error bounds are absent; subtraction can lose
/// relative accuracy for a small lower tail.
fn gmp_regularized_gamma_p(a: Float, x: Float) -> Float {
    Float::with_val(GMP_PRECISION, 1) - gmp_regularized_gamma_q(a, x)
}

/// Left-fold Float values into a default-precision rounded zero accumulator.
///
/// An empty slice returns zero. Each addition rounds; this is neither an exact
/// summation algorithm nor a certified enclosure.
fn gmp_sum(values: &[Float]) -> Float {
    values.iter().fold(gmp(0.0), |sum, value| sum + value)
}

/// Left-fold N separately rounded products into a default-precision sum.
///
/// Each product clones its left operand and inherits that precision; the sum uses
/// default precision. Empty arrays yield zero. This is not fused dot-product
/// rounding and imposes no work bound beyond the array length.
fn gmp_dot<const N: usize>(left: &[Float; N], right: &[Float; N]) -> Float {
    (0..N).fold(gmp(0.0), |sum, index| {
        sum + left[index].clone() * &right[index]
    })
}

/// Take eight unguarded Newton steps for erf(x)=target, seeded with target itself.
///
/// The derivative is `2/sqrt(pi)*exp(-x*x)`. Default-precision constants combine
/// with the input/estimate precision. Intended targets are in (-1,1), but no
/// domain, residual, convergence or nonzero-derivative check is made. Endpoint or
/// poorly conditioned inputs may produce inaccurate/nonfinite points without failure.
fn gmp_erfinv(target: Float) -> Float {
    let mut estimate = target.clone();
    let derivative_scale = gmp(2.0) / Float::with_val(GMP_PRECISION, Constant::Pi).sqrt();
    for _ in 0..8 {
        let error = estimate.clone().erf() - &target;
        let exponent: Float = -(estimate.clone() * &estimate);
        let derivative = derivative_scale.clone() * exponent.exp();
        estimate -= error / derivative;
    }
    estimate
}

/// Compute `sqrt(2)*erfinv(2*p-1)` using the fixed eight-step Newton helper.
///
/// Intended probabilities lie in (0,1); no check enforces this or certifies a
/// quantile. The final multiplication starts from the default-precision sqrt.
fn gmp_standard_normal_quantile(probability: Float) -> Float {
    let erf_argument = probability * 2 - 1;
    gmp_sqrt_two() * gmp_erfinv(erf_argument)
}

/// Bisect the ellipsoidal isometric-latitude equation at 256 working bits for 160 steps.
///
/// For positive axis ratio q and finite psi, set e=sqrt(abs(1-q*q)). Solve
/// `asinh(tan(phi))-e*atanh(e*sin(phi))=psi` for q<1, and the corresponding
/// plus/e*atan expression otherwise, within rounded endpoints +/-pi/2. Return
/// the final midpoint rounded to the default 128-bit precision.
///
/// Inputs are promoted from their existing Float values, not reconstructed exact
/// data. Squaring discards an axis sign; no domain, finite-value, bracket, residual
/// or convergence proof is checked. Rounded branch decisions and a fixed step
/// count provide a benchmark point, not a certified enclosure or exact selected root.
fn gmp_inverse_isometric_latitude(psi: Float, axis_ratio: Float) -> Float {
    let psi = Float::with_val(256, psi);
    let square = Float::with_val(256, axis_ratio).square();
    let oblate = square < 1;
    let eccentricity = (Float::with_val(256, 1) - square).abs().sqrt();
    let mut hi: Float = Float::with_val(256, Constant::Pi) / 2;
    let mut lo = -hi.clone();
    for _ in 0..160 {
        let midpoint: Float = Float::with_val(256, &lo + &hi) / 2;
        let argument = Float::with_val(256, &eccentricity * midpoint.clone().sin());
        let correction = Float::with_val(
            256,
            &eccentricity
                * if oblate {
                    argument.atanh()
                } else {
                    argument.atan()
                },
        );
        let value = if oblate {
            midpoint.clone().tan().asinh() - correction
        } else {
            midpoint.clone().tan().asinh() + correction
        };
        if value < psi {
            lo = midpoint;
        } else {
            hi = midpoint;
        }
    }
    let midpoint: Float = (lo + hi) / 2;
    Float::with_val(GMP_PRECISION, midpoint)
}

/// Evaluate probabilists' Hermite polynomials by `H_(k+1)=x*H_k-k*H_(k-1)`.
///
/// Seeds are default-precision one and a clone of x; n=0/1 return those seeds.
/// Later products inherit x precision. Arithmetic is rounded and loop work grows
/// with n; no exactness or whole-work bound is asserted.
fn gmp_hermite_probabilists(n: usize, x: &Float) -> Float {
    if n == 0 {
        return gmp(1.0);
    }
    let mut previous = gmp(1.0);
    let mut current = x.clone();
    for k in 1..n {
        let next = x.clone() * &current - previous * k;
        previous = current;
        current = next;
    }
    current
}

/// Compute a rounded unnormalized Gaussian moment integral between lo and hi.
///
/// Start with CDF(hi)-CDF(lo), then density(lo)-density(hi). For degree n>=2 use
/// `lo^(n-1)*pdf(lo)-hi^(n-1)*pdf(hi)+(n-1)*moment_(n-2)`.
/// Endpoints/order/finiteness are unchecked, and CDF subtraction can cancel.
/// Power exponents retain their usize width. Work grows with n and the
/// recurrence returns a rounded point without a directed error bound.
fn gmp_normal_interval_moment(lo: &Float, hi: &Float, n: usize) -> Float {
    let mass = gmp_standard_normal_cdf(hi.clone()) - gmp_standard_normal_cdf(lo.clone());
    if n == 0 {
        return mass;
    }
    let phi_lo = gmp_standard_normal_pdf(lo.clone());
    let phi_hi = gmp_standard_normal_pdf(hi.clone());
    let first = phi_lo.clone() - &phi_hi;
    if n == 1 {
        return first;
    }

    let mut two_back = mass;
    let mut one_back = first;
    for degree in 2..=n {
        let boundary = lo.clone().pow(degree - 1) * &phi_lo - hi.clone().pow(degree - 1) * &phi_hi;
        let current = boundary + two_back * (degree - 1);
        two_back = one_back;
        one_back = current;
    }
    one_back
}

/// Register rational construction, arithmetic, inspection and combined-operation pairs.
///
/// Main operands are 355/113 and -22/7, with wide dyadics, shared-denominator,
/// complex, root and mean fixtures. In-loop clones/temporaries and outputs are
/// timed/dropped by ordinary iteration; prepared operands are reused.
///
/// The five borrowed GMP arithmetic expressions are completed inside their timed
/// closures. Checked division guards the divisor on both sides. The 355/113 fixture
/// yields no exact binary64 value but admits finite outward bounds. Each backend
/// uses its own extraction strategy for square factors and its own work limits.
fn bench_rational_api(c: &mut Criterion) {
    let mut group = c.benchmark_group("gmp_rational_api");
    let lhs = rational(355, 113);
    let rhs = rational(-22, 7);
    let gmp_lhs = gmp_rational(355, 113);
    let gmp_rhs = gmp_rational(-22, 7);

    /// Register paired ordinary iterations, including each expression’s conversions and result drop.
    /// Each side is black-boxed and dropped as written; no matching result type or value is required.
    macro_rules! pair {
        ($name:literal, $hyperreal:expr, $gmp:expr) => {
            group.bench_function(BenchmarkId::new("hyperreal", $name), |b| {
                b.iter(|| black_box($hyperreal))
            });
            group.bench_function(BenchmarkId::new("gmp", $name), |b| {
                b.iter(|| black_box($gmp))
            });
        };
    }

    /// Require both timed closures to return owned rationals. Compare the complete
    /// values once before timing so a deferred Rug operand cannot stand in for arithmetic.
    macro_rules! arithmetic_pair {
        ($name:literal, $native:expr, $reference:expr) => {{
            let native = || -> Rational { $native };
            let reference = || -> GmpRational { $reference };
            assert_eq!(
                native(),
                reference().to_string().parse::<Rational>().unwrap(),
                "{}",
                $name
            );
            pair!($name, native(), reference());
        }};
    }

    pair!("zero", Rational::zero(), GmpRational::new());
    pair!("one", Rational::one(), GmpRational::from(1));
    pair!("from_integer", Rational::new(17), GmpRational::from(17));
    pair!("from_fraction", rational(355, 113), gmp_rational(355, 113));

    // Clearing by 70 gives [−12, 0, 45, −21] with content three.
    // Retain both outer buffers, including their last results, between calls.
    let row = [(-6, 35), (0, 1), (9, 14), (-3, 10)];
    let native = row.map(|(n, d)| rational(n, d));
    let refs = native.each_ref();
    let reference = row.map(|(n, d)| gmp_rational(n, d));
    let mut integers = Vec::with_capacity(row.len());
    let mut gmp_integers = Vec::with_capacity(row.len());
    Rational::write_primitive_bigint_ratio(&refs, &mut integers).unwrap();
    gmp_write_primitive_ratio(&reference, &mut gmp_integers);
    let expected = [-4, 0, 15, -7];
    assert_eq!(integers, expected.map(BigInt::from));
    assert_eq!(gmp_integers, expected.map(Integer::from));
    pair!(
        "write_primitive_bigint_ratio",
        {
            Rational::write_primitive_bigint_ratio(black_box(&refs), &mut integers).unwrap();
            black_box(&integers);
        },
        {
            gmp_write_primitive_ratio(black_box(&reference), &mut gmp_integers);
            black_box(&gmp_integers);
        }
    );

    let mixed = || Rational::from_mixed_fraction(black_box("-3 16/113")).unwrap();
    assert_eq!(mixed(), rational(-355, 113));
    group.bench_function(BenchmarkId::new("hyperreal", "from_mixed_fraction"), |b| {
        b.iter(mixed)
    });
    let transient = || TransientArithmetic::ReuseOnly.run(|| black_box(&lhs) + black_box(&rhs));
    assert_eq!(transient(), rational(-1, 791));
    group.bench_function(BenchmarkId::new("hyperreal", "transient_reuse_only"), |b| {
        b.iter(transient)
    });
    arithmetic_pair!("add", &lhs + &rhs, GmpRational::from(&gmp_lhs + &gmp_rhs));
    arithmetic_pair!("sub", &lhs - &rhs, GmpRational::from(&gmp_lhs - &gmp_rhs));
    arithmetic_pair!("mul", &lhs * &rhs, GmpRational::from(&gmp_lhs * &gmp_rhs));
    arithmetic_pair!("div", &lhs / &rhs, GmpRational::from(&gmp_lhs / &gmp_rhs));
    pair!(
        "checked_div",
        lhs.checked_div(&rhs),
        gmp_checked_div(&gmp_lhs, &gmp_rhs)
    );
    arithmetic_pair!("neg", -&lhs, GmpRational::from(-&gmp_lhs));
    pair!(
        "inverse",
        lhs.clone().inverse().unwrap(),
        gmp_lhs.clone().recip()
    );
    pair!(
        "powi_17",
        lhs.clone().powi(BigInt::from(17)).unwrap(),
        gmp_lhs.clone().pow(17_u32)
    );
    pair!("trunc", lhs.trunc(), gmp_lhs.clone().trunc());
    pair!(
        "fract",
        lhs.fract(),
        gmp_lhs.clone() - gmp_lhs.clone().trunc()
    );
    pair!("is_integer", lhs.is_integer(), gmp_lhs.is_integer());
    pair!("is_zero", lhs.is_zero(), gmp_lhs == 0);
    pair!("is_one", lhs.is_one(), gmp_lhs == 1);
    pair!("is_negative", lhs.is_negative(), gmp_lhs < 0);
    pair!("is_positive", lhs.is_positive(), gmp_lhs > 0);
    pair!("sign", lhs.sign(), gmp_lhs.cmp0());
    pair!(
        "numerator",
        lhs.numerator().clone(),
        gmp_lhs.numer().clone()
    );
    pair!(
        "denominator",
        lhs.denominator().clone(),
        gmp_lhs.denom().clone()
    );
    pair!(
        "is_dyadic",
        lhs.is_dyadic(),
        gmp_lhs.denom().is_power_of_two()
    );
    pair!(
        "to_f64",
        lhs.dyadic_to_f64_exact(),
        gmp_rational_exact_f64(&gmp_lhs)
    );
    pair!(
        "to_f64_enclosure",
        lhs.to_f64_enclosure(),
        gmp_rational_f64_enclosure(&gmp_lhs)
    );
    pair!(
        "to_integer",
        lhs.to_big_integer(),
        gmp_lhs.is_integer().then(|| gmp_lhs.numer().clone())
    );
    pair!(
        "ordering",
        lhs.partial_cmp(&rhs),
        gmp_lhs.partial_cmp(&gmp_rhs)
    );
    let dyadic_left_numerator =
        (BigUint::one() << 260_usize) | (BigUint::one() << 131_usize) | BigUint::from(3_u8);
    let dyadic_right_numerator =
        (BigUint::one() << 259_usize) | (BigUint::one() << 200_usize) | BigUint::from(5_u8);
    let dyadic_left = Rational::from_bigint_fraction(
        BigInt::from(dyadic_left_numerator.clone()),
        BigUint::one() << 192_usize,
    )
    .unwrap();
    let dyadic_right = Rational::from_bigint_fraction(
        BigInt::from(dyadic_right_numerator.clone()),
        BigUint::one() << 191_usize,
    )
    .unwrap();
    let gmp_dyadic_left = GmpRational::from((
        rug::Integer::from_digits(
            &dyadic_left_numerator.to_u64_digits(),
            rug::integer::Order::Lsf,
        ),
        rug::Integer::from(1) << 192,
    ));
    let gmp_dyadic_right = GmpRational::from((
        rug::Integer::from_digits(
            &dyadic_right_numerator.to_u64_digits(),
            rug::integer::Order::Lsf,
        ),
        rug::Integer::from(1) << 191,
    ));
    pair!(
        "ordering_wide_dyadic",
        dyadic_left.partial_cmp(&dyadic_right),
        gmp_dyadic_left.partial_cmp(&gmp_dyadic_right)
    );
    pair!(
        "average_pair",
        Rational::average_pair(&lhs, &rhs),
        (gmp_lhs.clone() + &gmp_rhs) / 2
    );

    let h_left = [rational(2, 3), rational(5, 7)];
    let h_right = [rational(11, 13), rational(17, 19)];
    let g_left = [gmp_rational(2, 3), gmp_rational(5, 7)];
    let g_right = [gmp_rational(11, 13), gmp_rational(17, 19)];
    pair!(
        "dot2",
        Rational::signed_product_sum2(
            [true, true],
            [[&h_left[0], &h_right[0]], [&h_left[1], &h_right[1]]],
        ),
        GmpRational::from(&g_left[0] * &g_right[0]) + GmpRational::from(&g_left[1] * &g_right[1])
    );

    let h_complex_left = [rational(2, 3), rational(5, 7)];
    let h_complex_right = [rational(11, 13), rational(-17, 19)];
    let g_complex_left = [gmp_rational(2, 3), gmp_rational(5, 7)];
    let g_complex_right = [gmp_rational(11, 13), gmp_rational(-17, 19)];
    pair!(
        "complex_product",
        Rational::complex_product_components(
            [&h_complex_left[0], &h_complex_left[1]],
            [&h_complex_right[0], &h_complex_right[1]],
        ),
        (
            g_complex_left[0].clone() * &g_complex_right[0]
                - g_complex_left[1].clone() * &g_complex_right[1],
            g_complex_left[0].clone() * &g_complex_right[1]
                + g_complex_left[1].clone() * &g_complex_right[0],
        )
    );
    pair!(
        "complex_quotient",
        Rational::complex_quotient_components(
            [&h_complex_left[0], &h_complex_left[1]],
            [&h_complex_right[0], &h_complex_right[1]],
        )
        .unwrap(),
        {
            let denominator = g_complex_right[0].clone() * &g_complex_right[0]
                + g_complex_right[1].clone() * &g_complex_right[1];
            (
                (g_complex_left[0].clone() * &g_complex_right[0]
                    + g_complex_left[1].clone() * &g_complex_right[1])
                    / &denominator,
                (g_complex_left[1].clone() * &g_complex_right[0]
                    - g_complex_left[0].clone() * &g_complex_right[1])
                    / denominator,
            )
        }
    );

    let large: BigInt = BigInt::from(1_u64) << 192;
    let large_denominator: BigUint = BigUint::from(1_u64) << 127;
    pair!(
        "from_bigint",
        Rational::from_bigint(large.clone()),
        GmpRational::from(rug::Integer::from(1) << 192)
    );
    pair!(
        "from_bigint_fraction",
        Rational::from_bigint_fraction(large.clone(), large_denominator.clone()).unwrap(),
        GmpRational::from((rug::Integer::from(1) << 192, rug::Integer::from(1) << 127))
    );

    let exact_square = rational(81, 16);
    let gmp_exact_square = gmp_rational(81, 16);
    pair!("is_perfect_power", exact_square.is_perfect_power(), {
        gmp_rational_is_perfect_power(&gmp_exact_square)
    });
    pair!("perfect_nth_root", exact_square.perfect_nth_root(4), {
        let (numerator, numerator_remainder) = gmp_exact_square
            .numer()
            .clone()
            .root_rem(rug::Integer::new(), 4);
        let (denominator, denominator_remainder) = gmp_exact_square
            .denom()
            .clone()
            .root_rem(rug::Integer::new(), 4);
        (numerator_remainder == 0 && denominator_remainder == 0)
            .then(|| GmpRational::from((numerator, denominator)))
    });
    pair!(
        "extract_square_reduced",
        exact_square.clone().extract_square_reduced(),
        (
            gmp_exact_square
                .numer()
                .clone()
                .root_rem(rug::Integer::new(), 2),
            gmp_exact_square
                .denom()
                .clone()
                .root_rem(rug::Integer::new(), 2),
        )
    );
    // The size hint admits the nonsquare 355/113 but declines a large exact square.
    // These controls keep a root test from passing as the benchmark reference.
    assert!(gmp_small_for_square_extraction(&gmp_lhs));
    assert!(lhs.is_small_for_square_extraction());
    let wide_square = Integer::from(1) << 5_000_u32;
    assert!(!gmp_small_for_square_extraction(&GmpRational::from(
        wide_square
    )));
    assert!(
        !Rational::from_bigint(BigInt::from(1) << 5_000_usize).is_small_for_square_extraction()
    );
    pair!(
        "is_small_for_square_extraction",
        black_box(&lhs).is_small_for_square_extraction(),
        gmp_small_for_square_extraction(black_box(&gmp_lhs))
    );
    pair!(
        "same_denominator",
        lhs.same_denominator(&rational(17, 113)),
        gmp_lhs.denom() == gmp_rational(17, 113).denom()
    );
    pair!(
        "shifted_big_integer",
        lhs.shifted_big_integer(12),
        (gmp_lhs.clone() << 12_u32).trunc().numer().clone()
    );

    let shared_h = [
        rational(2, 31),
        rational(3, 31),
        rational(5, 31),
        rational(7, 31),
    ];
    let shared_g = [
        gmp_rational(2, 31),
        gmp_rational(3, 31),
        gmp_rational(5, 31),
        gmp_rational(7, 31),
    ];
    pair!(
        "signed_product_sum",
        Rational::signed_product_sum(
            [true, false],
            [[&shared_h[0], &shared_h[1]], [&shared_h[2], &shared_h[3]]],
        ),
        shared_g[0].clone() * &shared_g[1] - shared_g[2].clone() * &shared_g[3]
    );
    pair!(
        "signed_product_sum_shared_denominator",
        Rational::signed_product_sum_shared_denominator(
            [true, false],
            [[&shared_h[0], &shared_h[1]], [&shared_h[2], &shared_h[3]]],
        ),
        Some(shared_g[0].clone() * &shared_g[1] - shared_g[2].clone() * &shared_g[3])
    );
    pair!(
        "signed_product_sum_ordering",
        Rational::signed_product_sum_ordering(
            [true, false],
            [[&shared_h[0], &shared_h[1]], [&shared_h[2], &shared_h[3]]],
        ),
        (shared_g[0].clone() * &shared_g[1] - shared_g[2].clone() * &shared_g[3]).cmp0()
    );
    let shared_h_refs = shared_h.iter().collect::<Vec<_>>();
    group.bench_function(BenchmarkId::new("hyperreal", "mean_refs"), |b| {
        b.iter(|| black_box(Rational::mean_refs(black_box(&shared_h_refs)).unwrap()))
    });
    group.bench_function(BenchmarkId::new("gmp", "mean_refs"), |b| {
        b.iter(|| {
            let sum = shared_g.iter().fold(GmpRational::new(), |mut sum, value| {
                sum += value;
                sum
            });
            black_box(sum / 4)
        })
    });
    let mean3_h = [rational(2, 31), rational(3, 37), rational(5, 41)];
    let mean3_g = [
        gmp_rational(2, 31),
        gmp_rational(3, 37),
        gmp_rational(5, 41),
    ];
    group.bench_function(BenchmarkId::new("hyperreal", "mean3_refs"), |b| {
        b.iter(|| {
            black_box(Rational::mean3_refs([
                black_box(&mean3_h[0]),
                black_box(&mean3_h[1]),
                black_box(&mean3_h[2]),
            ]))
        })
    });
    group.bench_function(BenchmarkId::new("gmp", "mean3_refs"), |b| {
        b.iter(|| black_box((mean3_g[0].clone() + &mean3_g[1] + &mean3_g[2]) / 3))
    });

    group.finish();
}

/// Register seventeen arithmetic, power, integer-rounding and angle-conversion pairs.
///
/// The shared helpers import finite binary64 fixtures outside timing, then time
/// cloning, operation and output destruction. Rational Real arithmetic may finish
/// exactly; symbolic angle/power results need not be numerically evaluated. MPFR
/// points use default precision. Unwrap checks success, not equivalent outputs or
/// rounding policies outside these fixtures.
fn bench_real_arithmetic_api(c: &mut Criterion) {
    let mut group = c.benchmark_group("gmp_real_arithmetic_api");

    bench_real_binary(&mut group, "add", 3.25, -1.125, |a, b| a + b, |a, b| a + b);
    bench_real_binary(&mut group, "sub", 3.25, -1.125, |a, b| a - b, |a, b| a - b);
    bench_real_binary(&mut group, "mul", 3.25, -1.125, |a, b| a * b, |a, b| a * b);
    bench_real_binary(
        &mut group,
        "div",
        3.25,
        -1.125,
        |a, b| (a / b).unwrap(),
        |a, b| a / b,
    );
    bench_real_binary(
        &mut group,
        "pow",
        2.5,
        1.25,
        |a, b| a.pow(b).unwrap(),
        |a, b| a.pow(&b),
    );
    bench_real_binary(
        &mut group,
        "rem_euclid",
        -7.5,
        2.0,
        |a, b| a.rem_euclid_certified(&b).unwrap(),
        |a, b| {
            let q = (a.clone() / &b).floor();
            a - q * b
        },
    );
    bench_real_unary(&mut group, "neg", 3.25, |x| -x, |x| -x);
    bench_real_unary(&mut group, "abs", -3.25, |x| x.abs(), |x| x.abs());
    bench_real_unary(
        &mut group,
        "inverse",
        3.25,
        |x| x.inverse().unwrap(),
        Float::recip,
    );
    bench_real_unary(
        &mut group,
        "powi_17",
        1.25,
        |x| x.powi_i64(17).unwrap(),
        |x| x.pow(17_u32),
    );
    bench_real_unary(
        &mut group,
        "floor",
        3.75,
        |x| Real::integer(x.floor_certified().unwrap()),
        Float::floor,
    );
    bench_real_unary(
        &mut group,
        "ceil",
        3.25,
        |x| Real::integer(x.ceil_certified().unwrap()),
        Float::ceil,
    );
    bench_real_unary(
        &mut group,
        "trunc",
        -3.75,
        |x| Real::integer(x.trunc_certified().unwrap()),
        Float::trunc,
    );
    bench_real_unary(
        &mut group,
        "round",
        3.75,
        |x| Real::integer(x.round_certified().unwrap()),
        Float::round,
    );
    bench_real_unary(
        &mut group,
        "fract",
        3.75,
        |x| x.fract_certified().unwrap(),
        Float::fract,
    );
    bench_real_unary(
        &mut group,
        "to_radians",
        45.0,
        |x| x.to_radians(),
        |x| x * Float::with_val(GMP_PRECISION, Constant::Pi) / 180,
    );
    bench_real_unary(
        &mut group,
        "to_degrees",
        0.75,
        |x| x.to_degrees(),
        |x| x * 180 / Float::with_val(GMP_PRECISION, Constant::Pi),
    );

    group.finish();
}

/// Compare elementary constructors plus selected evaluated elliptic/inverse workloads.
///
/// General unary/binary/ternary rows pair exact Real construction with rounded
/// MPFR points. The local unary macros require Ok only on fallible Real methods;
/// numerical checks for the normalized sinc and cosine quotient live in the
/// integration suite. The MPFR cosine quotient uses the half-angle formula.
///
/// Jacobi/Legendre and inverse rows instead force native -128 rational intervals
/// and use 1024-bit series/AGM-derived points. Carlson RF/RD use only circular
/// fixtures (0,1,1), with 128-bit pi identities as references. Inverse isometric
/// latitude uses exact binary64 imports 0.5/0.6 and the 256-to-128 bisection helper.
/// Before timing, -144 enclosures of native-minus-adopted-reference must lie
/// within +/-2^-124. This tests closeness to a rounded point, not containment of
/// the exact mathematical reference or equal completed output contracts.
///
/// Preparatory checks run even with Criterion row filters. They can warm shared
/// state; timed expressions are reconstructed, not guaranteed globally cold.
/// Ordinary iteration includes cloning/construction/evaluation and output drops.
fn bench_real_elementary_api(c: &mut Criterion) {
    let mut group = c.benchmark_group("gmp_real_elementary_api");

    let argument: Real = "0.75".parse().unwrap();
    let parameter: Real = "0.5".parse().unwrap();
    let native = || argument.clone().jacobi_epsilon(&parameter).unwrap();
    let reference = || {
        let amplitude = inverse_legendre_oracle::inverse(&argument, &parameter, false);
        legendre_oracle::series(&legendre_oracle::native(amplitude), &parameter)[1].clone()
    };
    let [lo, hi] = (native() - legendre_oracle::native(reference()))
        .certified_rational_interval(-144)
        .unwrap();
    let tolerance = Rational::fraction(1, 2).unwrap().powi(124.into()).unwrap();
    assert!(lo >= -tolerance.clone() && hi <= tolerance);
    group.bench_function(
        BenchmarkId::new("hyperreal_evaluated_p128", "jacobi_epsilon"),
        |b| b.iter(|| black_box(native().certified_rational_interval(-128).unwrap())),
    );
    group.bench_function(
        BenchmarkId::new("mpfr1024_point_reference", "jacobi_epsilon"),
        |b| b.iter(|| black_box(reference())),
    );

    let native = || {
        let (sn, cn, dn, epsilon) = argument.clone().jacobi_sncndn_epsilon(&parameter).unwrap();
        [sn, cn, dn, epsilon]
    };
    let reference = || {
        let [sn, cn, dn] = jacobi_oracle::values(&argument, &parameter);
        let amplitude = inverse_legendre_oracle::inverse(&argument, &parameter, false);
        let epsilon =
            legendre_oracle::series(&legendre_oracle::native(amplitude), &parameter)[1].clone();
        [sn, cn, dn, epsilon]
    };
    for (actual, expected) in native().into_iter().zip(reference()) {
        let [lo, hi] = (actual - legendre_oracle::native(expected))
            .certified_rational_interval(-144)
            .unwrap();
        let tolerance = Rational::fraction(1, 2).unwrap().powi(124.into()).unwrap();
        assert!(lo >= -tolerance.clone() && hi <= tolerance);
    }
    group.bench_function(
        BenchmarkId::new("hyperreal_evaluated_p128", "jacobi_sncndn_epsilon"),
        |b| b.iter(|| black_box(native().map(|v| v.certified_rational_interval(-128).unwrap()))),
    );
    group.bench_function(
        BenchmarkId::new("mpfr1024_point_reference", "jacobi_sncndn_epsilon"),
        |b| b.iter(|| black_box(reference())),
    );

    let native = || {
        let (sn, cn, dn) = argument.clone().jacobi_sncndn(&parameter).unwrap();
        [sn, cn, dn]
    };
    let reference = || jacobi_oracle::values(&argument, &parameter);
    for (actual, expected) in native().into_iter().zip(reference()) {
        let [lo, hi] = (actual - legendre_oracle::native(expected))
            .certified_rational_interval(-144)
            .unwrap();
        let tolerance = Rational::fraction(1, 2).unwrap().powi(124.into()).unwrap();
        assert!(lo >= -tolerance.clone() && hi <= tolerance);
    }
    group.bench_function(
        BenchmarkId::new("hyperreal_evaluated_p128", "jacobi_sncndn"),
        |b| b.iter(|| black_box(native().map(|v| v.certified_rational_interval(-128).unwrap()))),
    );
    group.bench_function(
        BenchmarkId::new("mpfr1024_point_reference", "jacobi_sncndn"),
        |b| b.iter(|| black_box(reference())),
    );

    for (name, second) in [("jacobi_amplitude", false), ("inverse_elliptic_e", true)] {
        let parameter: Real = "0.5".parse().unwrap();
        let argument: Real = "0.75".parse().unwrap();
        let native = || {
            if second {
                argument.clone().inverse_elliptic_e(&parameter)
            } else {
                argument.clone().jacobi_amplitude(&parameter)
            }
            .unwrap()
        };
        let reference = || inverse_legendre_oracle::inverse(&argument, &parameter, second);
        let expected = legendre_oracle::native(reference());
        let [lo, hi] = (native() - expected)
            .certified_rational_interval(-144)
            .unwrap();
        let tolerance = Rational::fraction(1, 2).unwrap().powi(124.into()).unwrap();
        assert!(lo >= -tolerance.clone() && hi <= tolerance);
        group.bench_function(BenchmarkId::new("hyperreal_evaluated_p128", name), |b| {
            b.iter(|| black_box(native().certified_rational_interval(-128).unwrap()))
        });
        group.bench_function(BenchmarkId::new("mpfr1024_point_reference", name), |b| {
            b.iter(|| black_box(reference()))
        });
    }

    // All four native APIs are evaluated, with independent AGM / integrand
    // series point references. These different contracts imply no speed ratio.
    for name in [
        "elliptic_k",
        "elliptic_e_complete",
        "elliptic_f",
        "elliptic_e",
    ] {
        let parameter: Real = "0.5".parse().unwrap();
        let amplitude: Real = "0.75".parse().unwrap();
        let native = || {
            match name {
                "elliptic_k" => Real::elliptic_k(&parameter),
                "elliptic_e_complete" => Real::elliptic_e_complete(&parameter),
                "elliptic_f" => amplitude.clone().elliptic_f(&parameter),
                _ => amplitude.clone().elliptic_e(&parameter),
            }
            .unwrap()
        };
        let reference = || {
            let values = if matches!(name, "elliptic_k" | "elliptic_e_complete") {
                legendre_oracle::complete(&(Real::one() - &parameter))
            } else {
                legendre_oracle::series(&amplitude, &parameter)
            };
            values[usize::from(matches!(name, "elliptic_e" | "elliptic_e_complete"))].clone()
        };
        let expected = legendre_oracle::native(reference());
        let [lo, hi] = (native() - expected)
            .certified_rational_interval(-144)
            .unwrap();
        let tolerance = Rational::fraction(1, 2).unwrap().powi(124.into()).unwrap();
        assert!(lo >= -tolerance.clone() && hi <= tolerance);
        group.bench_function(BenchmarkId::new("hyperreal_evaluated_p128", name), |b| {
            b.iter(|| black_box(native().certified_rational_interval(-128).unwrap()))
        });
        group.bench_function(BenchmarkId::new("mpfr1024_point_reference", name), |b| {
            b.iter(|| black_box(reference()))
        });
    }

    // Carlson circular limits RF(0,1,1)=pi/2 and RD(0,1,1)=3*pi/4.
    // Both native rows force refinement. MPFR evaluates the independent
    // circular identity, not a general Carlson implementation; the standalone
    // elliptic_integrals bench additionally compares noncircular RF with AGM.
    for (name, second) in [("elliptic_rf", false), ("elliptic_rd", true)] {
        let native = || {
            if second {
                Real::elliptic_rd(&Real::zero(), &Real::one(), &Real::one())
            } else {
                Real::elliptic_rf(&Real::zero(), &Real::one(), &Real::one())
            }
            .unwrap()
        };
        let oracle = || -> Float {
            Float::with_val(GMP_PRECISION, Constant::Pi) * if second { 3 } else { 1 }
                / if second { 4 } else { 2 }
        };
        let expected = oracle().to_rational().unwrap();
        let expected: Real = expected.to_string().parse().unwrap();
        let [lo, hi] = (native() - expected)
            .certified_rational_interval(-144)
            .unwrap();
        let tolerance = Rational::fraction(1, 2).unwrap().powi(124.into()).unwrap();
        assert!(lo >= -tolerance.clone() && hi <= tolerance);
        group.bench_function(BenchmarkId::new("hyperreal_evaluated_p128", name), |b| {
            b.iter(|| black_box(native().certified_rational_interval(-128).unwrap()))
        });
        group.bench_function(BenchmarkId::new("mpfr_circular_identity", name), |b| {
            b.iter(|| black_box(oracle()))
        });
    }

    // Force evaluated output on both sides. The existing general helper times
    // lazy Real construction; that would not exercise this inverse solver.
    let isometric_input = real(0.5);
    let isometric_axis = real(0.6);
    let oracle = gmp_inverse_isometric_latitude(gmp(0.5), gmp(0.6));
    let expected = oracle.to_rational().unwrap();
    let expected = Real::new(
        Rational::from_bigint_fraction(
            expected.numer().to_string().parse().unwrap(),
            expected.denom().to_string().parse().unwrap(),
        )
        .unwrap(),
    );
    let actual = isometric_input
        .clone()
        .inverse_isometric_latitude(&isometric_axis)
        .unwrap();
    let [lo, hi] = (&actual - &expected)
        .certified_rational_interval(-144)
        .unwrap();
    let error = Rational::fraction(1, 2)
        .unwrap()
        .powi(BigInt::from(124))
        .unwrap();
    assert!(lo >= -error.clone() && hi <= error);
    group.bench_function(
        BenchmarkId::new("hyperreal_evaluated_p128", "inverse_isometric_latitude"),
        |b| {
            b.iter(|| {
                black_box(
                    black_box(isometric_input.clone())
                        .inverse_isometric_latitude(black_box(&isometric_axis))
                        .unwrap()
                        .certified_rational_interval(-128)
                        .unwrap(),
                )
            })
        },
    );
    group.bench_function(
        BenchmarkId::new("mpfr256_bisection_to128", "inverse_isometric_latitude"),
        |b| {
            b.iter(|| {
                black_box(gmp_inverse_isometric_latitude(
                    black_box(gmp(0.5)),
                    black_box(gmp(0.6)),
                ))
            })
        },
    );

    /// Pair a fallible Real unary method, unwrapped for success, with a Float method.
    /// Delegate import, cloning and timing to bench_real_unary without forcing native evaluation.
    macro_rules! unary_result {
        ($name:literal, $input:expr, $hyper:ident, $gmp:ident) => {
            bench_real_unary(
                &mut group,
                $name,
                $input,
                |x| x.$hyper().unwrap(),
                Float::$gmp,
            );
        };
    }
    /// Pair infallible Real/Float unary methods through the common unary timing helper.
    /// No equality, domain or precision-equivalence assertion is introduced.
    macro_rules! unary_value {
        ($name:literal, $input:expr, $hyper:ident, $gmp:ident) => {
            bench_real_unary(&mut group, $name, $input, Real::$hyper, Float::$gmp);
        };
    }

    unary_result!("sqrt", 2.0, sqrt, sqrt);
    unary_result!("cbrt", -2.0, cbrt, cbrt);
    bench_real_unary(
        &mut group,
        "root_n_5",
        17.0,
        |x| x.root_n(5).unwrap(),
        |x| x.root(5),
    );
    unary_result!("exp", 0.75, exp, exp);
    unary_result!("exp2", 0.75, exp2, exp2);
    unary_result!("exp10", 0.75, exp10, exp10);
    unary_result!("ln", 1.75, ln, ln);
    unary_result!("log2", 17.0, log2, log2);
    unary_result!("log10", 17.0, log10, log10);
    unary_result!("ln_1p", 1.0e-9, ln_1p, ln_1p);
    bench_real_unary(
        &mut group,
        "ln_1m",
        1.0e-9,
        |x| x.ln_1m().unwrap(),
        |x| (Float::with_val(GMP_PRECISION, 1) - x).ln(),
    );
    unary_result!("log1p", 1.0e-9, log1p, ln_1p);
    bench_real_unary(
        &mut group,
        "log1m",
        1.0e-9,
        |x| x.log1m().unwrap(),
        |x| (Float::with_val(GMP_PRECISION, 1) - x).ln(),
    );
    unary_value!("expm1", 1.0e-9, expm1, exp_m1);
    unary_value!("sin", 0.75, sin, sin);
    unary_value!("cos", 0.75, cos, cos);
    unary_result!("tan", 0.75, tan, tan);
    unary_result!("cot", 0.75, cot, cot);
    unary_result!("asin", 0.75, asin, asin);
    unary_result!("acos", 0.75, acos, acos);
    unary_result!("atan", 0.75, atan, atan);
    unary_result!("sinh", 0.75, sinh, sinh);
    unary_result!("cosh", 0.75, cosh, cosh);
    unary_result!("tanh", 0.75, tanh, tanh);
    unary_result!("asinh", 0.75, asinh, asinh);
    unary_result!("acosh", 1.75, acosh, acosh);
    unary_result!("atanh", 0.75, atanh, atanh);
    bench_real_unary(&mut group, "sin_pi", 0.75, Real::sin_pi, Float::sin_pi);
    bench_real_unary(&mut group, "cos_pi", 0.75, Real::cos_pi, Float::cos_pi);
    bench_real_unary(
        &mut group,
        "tan_pi",
        0.75,
        |x| x.tan_pi().unwrap(),
        Float::tan_pi,
    );
    bench_real_unary(
        &mut group,
        "cot_pi",
        0.75,
        |x| x.cot_pi().unwrap(),
        |x| (x * Float::with_val(GMP_PRECISION, Constant::Pi)).cot(),
    );
    bench_real_unary(
        &mut group,
        "sinc",
        0.75,
        |x| x.sinc().unwrap(),
        |x| x.clone().sin() / x,
    );
    bench_real_unary(
        &mut group,
        "sinc_pi",
        0.75,
        |x| x.sinc_pi().unwrap(),
        gmp_sinc_pi,
    );
    bench_real_unary(&mut group, "cosc", 0.75, |x| x.cosc().unwrap(), gmp_cosc);
    unary_value!("erf", 0.75, erf, erf);
    unary_value!("erfc", 0.75, erfc, erfc);
    bench_real_unary(
        &mut group,
        "erfinv",
        0.5,
        |x| x.erfinv().unwrap(),
        gmp_erfinv,
    );
    bench_real_unary(
        &mut group,
        "erfcinv",
        0.5,
        |x| x.erfcinv().unwrap(),
        |x| gmp_erfinv(gmp(1.0) - x),
    );
    unary_result!("gamma", 3.5, gamma, gamma);
    unary_result!("lgamma", 3.5, lgamma, ln_gamma);

    bench_real_binary(
        &mut group,
        "atan2",
        0.75,
        -0.5,
        |y, x| y.atan2(x).unwrap(),
        |y, x| y.atan2(&x),
    );
    bench_real_binary(
        &mut group,
        "logaddexp",
        20.0,
        19.5,
        |a, b| Real::logaddexp(&a, &b).unwrap(),
        |a, b| (a.exp() + b.exp()).ln(),
    );
    bench_real_binary(
        &mut group,
        "logsubexp",
        20.0,
        19.5,
        |a, b| Real::logsubexp(&a, &b).unwrap(),
        |a, b| (a.exp() - b.exp()).ln(),
    );
    bench_real_binary(
        &mut group,
        "hypot2",
        3.0,
        4.0,
        |a, b| Real::hypot2(&a, &b).unwrap(),
        |a, b| a.hypot(&b),
    );
    bench_real_ternary(
        &mut group,
        "hypot3",
        [2.0, 3.0, 6.0],
        |x, y, z| Real::hypot3(&x, &y, &z).unwrap(),
        |x, y, z| x.hypot(&y).hypot(&z),
    );
    bench_real_binary(
        &mut group,
        "hypot_minus",
        5.0,
        4.0,
        |x, y| Real::hypot_minus(&x, &y).unwrap(),
        |x, y| x.clone().hypot(&y) - x,
    );
    bench_real_binary(
        &mut group,
        "beta",
        2.5,
        3.5,
        |a, b| Real::beta(&a, &b).unwrap(),
        |a, b| {
            let sum = a.clone() + &b;
            a.gamma() * b.gamma() / sum.gamma()
        },
    );
    bench_real_binary(
        &mut group,
        "ln_beta",
        2.5,
        3.5,
        |a, b| Real::ln_beta(&a, &b).unwrap(),
        |a, b| {
            let sum = a.clone() + &b;
            a.ln_gamma() + b.ln_gamma() - sum.ln_gamma()
        },
    );
    bench_real_binary(
        &mut group,
        "lbeta",
        2.5,
        3.5,
        |a, b| Real::lbeta(&a, &b).unwrap(),
        |a, b| {
            let sum = a.clone() + &b;
            a.ln_gamma() + b.ln_gamma() - sum.ln_gamma()
        },
    );
    bench_real_unary(
        &mut group,
        "pow_rational_5_over_3",
        2.5,
        |x| x.pow_rational(rational(5, 3)).unwrap(),
        |x| x.pow(gmp(5.0) / 3),
    );

    group.finish();
}

/// Register stable/Gaussian/scientific formula pairs on fixed binary64 fixtures.
///
/// Real methods generally retain exact results; MPFR uses direct rounded formulas,
/// including subtractions that can cancel and unguarded Newton quantiles. Integer
/// beta parameters, Hermite degree six, the fixed eighth moment 105 and fourth
/// interval moments are finite examples, not general support proofs.
///
/// The lower-tail inverse Mills row evaluates density divided by cumulative
/// probability. The benchmark includes input clones and output destruction.
fn bench_real_derived_api(c: &mut Criterion) {
    let mut group = c.benchmark_group("gmp_real_derived_api");

    bench_real_unary(
        &mut group,
        "sqrt1pm1",
        1.0e-9,
        |x| x.sqrt1pm1().unwrap(),
        |x| (Float::with_val(GMP_PRECISION, 1) + x).sqrt() - 1,
    );
    bench_real_unary(
        &mut group,
        "sqrt1m1",
        1.0e-9,
        |x| x.sqrt1m1().unwrap(),
        |x| (Float::with_val(GMP_PRECISION, 1) - x).sqrt() - 1,
    );
    bench_real_unary(
        &mut group,
        "softplus",
        20.0,
        |x| x.softplus().unwrap(),
        |x| (Float::with_val(GMP_PRECISION, 1) + x.exp()).ln(),
    );
    bench_real_unary(
        &mut group,
        "sigmoid",
        -7.0,
        |x| x.sigmoid().unwrap(),
        |x| Float::with_val(GMP_PRECISION, 1) / (Float::with_val(GMP_PRECISION, 1) + (-x).exp()),
    );
    bench_real_unary(
        &mut group,
        "logit",
        0.75,
        |x| x.logit().unwrap(),
        |x| {
            let one_minus_x = Float::with_val(GMP_PRECISION, 1) - &x;
            (x / one_minus_x).ln()
        },
    );
    bench_real_unary(
        &mut group,
        "erfcx",
        4.0,
        |x| x.erfcx().unwrap(),
        |x| (x.clone() * &x).exp() * x.erfc(),
    );
    bench_real_unary(
        &mut group,
        "dnorm",
        1.25,
        |x| x.dnorm().unwrap(),
        gmp_standard_normal_pdf,
    );
    bench_real_unary(
        &mut group,
        "pnorm",
        1.25,
        |x| x.pnorm().unwrap(),
        gmp_standard_normal_cdf,
    );
    bench_real_unary(
        &mut group,
        "pnorm_upper",
        1.25,
        |x| x.pnorm_upper().unwrap(),
        gmp_standard_normal_sf,
    );
    bench_real_unary(
        &mut group,
        "normal_sf",
        6.0,
        |x| x.normal_sf().unwrap(),
        gmp_standard_normal_sf,
    );
    bench_real_unary(
        &mut group,
        "log_pnorm",
        -6.0,
        |x| x.log_pnorm().unwrap(),
        |x| gmp_standard_normal_cdf(x).ln(),
    );
    bench_real_unary(
        &mut group,
        "log_normal_sf",
        6.0,
        |x| x.log_normal_sf().unwrap(),
        |x| gmp_standard_normal_sf(x).ln(),
    );
    bench_real_unary(
        &mut group,
        "log_dnorm",
        6.0,
        |x| x.log_dnorm().unwrap(),
        |x| gmp_standard_normal_pdf(x).ln(),
    );
    bench_real_binary(
        &mut group,
        "normal_interval",
        -0.25,
        0.75,
        |lo, hi| Real::normal_interval(&lo, &hi).unwrap(),
        |lo, hi| gmp_standard_normal_cdf(hi) - gmp_standard_normal_cdf(lo),
    );
    bench_real_binary(
        &mut group,
        "pnorm_diff",
        -0.25,
        0.75,
        |lo, hi| Real::pnorm_diff(&lo, &hi).unwrap(),
        |lo, hi| gmp_standard_normal_cdf(hi) - gmp_standard_normal_cdf(lo),
    );
    bench_real_ternary(
        &mut group,
        "normal_pdf",
        [1.5, 0.25, 1.75],
        |x, mean, sigma| x.normal_pdf(&mean, &sigma).unwrap(),
        |x, mean, sigma| gmp_standard_normal_pdf((x - mean) / &sigma) / sigma,
    );
    bench_real_ternary(
        &mut group,
        "normal_cdf",
        [1.5, 0.25, 1.75],
        |x, mean, sigma| x.normal_cdf(&mean, &sigma).unwrap(),
        |x, mean, sigma| gmp_standard_normal_cdf((x - mean) / sigma),
    );
    bench_real_ternary(
        &mut group,
        "normal_survival",
        [1.5, 0.25, 1.75],
        |x, mean, sigma| x.normal_survival(&mean, &sigma).unwrap(),
        |x, mean, sigma| gmp_standard_normal_sf((x - mean) / sigma),
    );
    bench_real_unary(
        &mut group,
        "normal_mills",
        6.0,
        |x| x.normal_mills().unwrap(),
        |x| gmp_standard_normal_sf(x.clone()) / gmp_standard_normal_pdf(x),
    );
    bench_real_unary(
        &mut group,
        "normal_hazard",
        6.0,
        |x| x.normal_hazard().unwrap(),
        |x| gmp_standard_normal_pdf(x.clone()) / gmp_standard_normal_sf(x),
    );
    bench_real_unary(
        &mut group,
        "normal_log_hazard",
        6.0,
        |x| x.normal_log_hazard().unwrap(),
        |x| gmp_standard_normal_pdf(x.clone()).ln() - gmp_standard_normal_sf(x).ln(),
    );
    bench_real_unary(
        &mut group,
        "normal_inverse_mills",
        0.0,
        |x| x.normal_inverse_mills().unwrap(),
        gmp_normal_inverse_mills,
    );
    bench_real_unary(
        &mut group,
        "qnorm",
        0.75,
        |x| x.qnorm().unwrap(),
        gmp_standard_normal_quantile,
    );
    bench_real_unary(
        &mut group,
        "qnorm_upper",
        0.25,
        |x| x.qnorm_upper().unwrap(),
        |x| gmp_standard_normal_quantile(gmp(1.0) - x),
    );
    bench_real_ternary(
        &mut group,
        "normal_quantile",
        [0.75, 1.25, 2.5],
        |probability, mean, sigma| probability.normal_quantile(&mean, &sigma).unwrap(),
        |probability, mean, sigma| mean + sigma * gmp_standard_normal_quantile(probability),
    );
    bench_real_binary(
        &mut group,
        "regularized_gamma_p",
        2.5,
        3.75,
        |a, x| Real::regularized_gamma_p(&a, &x).unwrap(),
        gmp_regularized_gamma_p,
    );
    bench_real_binary(
        &mut group,
        "regularized_gamma_q",
        2.5,
        3.75,
        |a, x| Real::regularized_gamma_q(&a, &x).unwrap(),
        gmp_regularized_gamma_q,
    );
    bench_real_unary(
        &mut group,
        "chi_square_cdf_k5",
        7.5,
        |x| Real::chi_square_cdf(&x, 5).unwrap(),
        |x| gmp_regularized_gamma_p(gmp(2.5), x / 2),
    );
    bench_real_unary(
        &mut group,
        "chi_square_sf_k5",
        7.5,
        |x| Real::chi_square_sf(&x, 5).unwrap(),
        |x| gmp_regularized_gamma_q(gmp(2.5), x / 2),
    );
    bench_real_ternary(
        &mut group,
        "regularized_beta_integer",
        [3.0, 4.0, 0.4],
        |a, b, x| Real::regularized_beta(&a, &b, &x).unwrap(),
        |_, _, x| gmp_regularized_beta_integer(3, 4, x).unwrap(),
    );
    bench_real_ternary(
        &mut group,
        "regularized_beta_q_integer",
        [3.0, 4.0, 0.4],
        |a, b, x| Real::regularized_beta_q(&a, &b, &x).unwrap(),
        |_, _, x| gmp(1.0) - gmp_regularized_beta_integer(3, 4, x).unwrap(),
    );
    bench_real_unary(
        &mut group,
        "hermite_probabilists_n6",
        1.25,
        |x| Real::hermite_probabilists(6, &x),
        |x| gmp_hermite_probabilists(6, &x),
    );
    bench_real_unary(
        &mut group,
        "dnorm_derivative_n6",
        1.25,
        |x| x.dnorm_derivative(6).unwrap(),
        |x| gmp_hermite_probabilists(6, &x) * gmp_standard_normal_pdf(x),
    );
    bench_real_unary(
        &mut group,
        "gaussian_derivative_n6",
        1.25,
        |x| x.gaussian_derivative(6).unwrap(),
        |x| gmp_hermite_probabilists(6, &x) * gmp_standard_normal_pdf(x),
    );

    group.bench_function(
        BenchmarkId::new("hyperreal", "standard_normal_moment_n8"),
        |b| b.iter(|| black_box(Real::standard_normal_moment(8))),
    );
    group.bench_function(
        BenchmarkId::new("gmp_mpfr128", "standard_normal_moment_n8"),
        |b| b.iter(|| black_box(gmp(105.0))),
    );
    bench_real_binary(
        &mut group,
        "normal_interval_moment_n4",
        -0.5,
        1.25,
        |lo, hi| Real::normal_interval_moment(&lo, &hi, 4).unwrap(),
        |lo, hi| gmp_normal_interval_moment(&lo, &hi, 4),
    );
    bench_real_binary(
        &mut group,
        "truncated_normal_mean",
        -0.5,
        1.25,
        |lo, hi| Real::truncated_normal_mean(&lo, &hi).unwrap(),
        |lo, hi| {
            let mass = gmp_standard_normal_cdf(hi.clone()) - gmp_standard_normal_cdf(lo.clone());
            (gmp_standard_normal_pdf(lo) - gmp_standard_normal_pdf(hi)) / mass
        },
    );
    bench_real_binary(
        &mut group,
        "truncated_normal_variance",
        -0.5,
        1.25,
        |lo, hi| Real::truncated_normal_variance(&lo, &hi).unwrap(),
        |lo, hi| {
            let mass = gmp_standard_normal_cdf(hi.clone()) - gmp_standard_normal_cdf(lo.clone());
            let phi_lo = gmp_standard_normal_pdf(lo.clone());
            let phi_hi = gmp_standard_normal_pdf(hi.clone());
            let mean = (phi_lo.clone() - &phi_hi) / &mass;
            gmp(1.0) + (lo * phi_lo - hi * phi_hi) / mass - mean.clone() * mean
        },
    );

    group.finish();
}

/// Register dot/product-sum, affine and polynomial pairs on prepared dyadic inputs.
///
/// Real retains exact arithmetic; MPFR evaluates rounded left folds and separate
/// multiply/add operations. Some two/three-lane partners build cloned arrays
/// inside timing, while four-lane partners borrow existing arrays. Horner rows
/// use coefficients in ascending degree and x=3/4; the rational-polynomial partner
/// computes numerator/denominator separately before rounded division.
/// The positive-scale row consumes only the sign. The dyadic cubic
/// and all its Horner intermediates are exactly representable in MPFR.
///
/// The local linear_pair macro adds no equivalence, fused-rounding or certificate
/// check. All in-loop allocations/clones and output drops are measured; active
/// API labels do not require a particular dispatch path.
fn bench_real_linear_algebra_api(c: &mut Criterion) {
    let mut group = c.benchmark_group("gmp_real_linear_algebra_api");

    bench_real_ternary(
        &mut group,
        "mul_add",
        [1.25, -3.5, 0.75],
        |a, b, c| Real::mul_add(&a, &b, &c),
        |a, b, c| a * b + c,
    );

    let h_values = [real(1.25), real(-3.5), real(0.75), real(2.0)];
    let g_values = [gmp(1.25), gmp(-3.5), gmp(0.75), gmp(2.0)];
    group.bench_function(BenchmarkId::new("hyperreal", "diff_of_products"), |b| {
        b.iter(|| {
            black_box(Real::diff_of_products(
                &h_values[0],
                &h_values[1],
                &h_values[2],
                &h_values[3],
            ))
        })
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "diff_of_products"), |b| {
        b.iter(|| {
            black_box(g_values[0].clone() * &g_values[1] - g_values[2].clone() * &g_values[3])
        })
    });

    let h_left = [real(1.25), real(-3.5), real(0.75), real(2.0)];
    let h_right = [real(2.0), real(0.75), real(-3.5), real(1.25)];
    let g_left = [gmp(1.25), gmp(-3.5), gmp(0.75), gmp(2.0)];
    let g_right = [gmp(2.0), gmp(0.75), gmp(-3.5), gmp(1.25)];
    group.bench_function(BenchmarkId::new("hyperreal", "sum_products"), |b| {
        b.iter(|| black_box(Real::sum_products(&h_left, &h_right).unwrap()))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "sum_products"), |b| {
        b.iter(|| {
            black_box((0..4).fold(gmp(0.0), |sum, index| {
                sum + g_left[index].clone() * &g_right[index]
            }))
        })
    });

    /// Register exact-expression and rounded-point linear-algebra closures as ordinary iterations.
    /// Measure their written clones/allocations and output drops without comparing results.
    macro_rules! linear_pair {
        ($name:literal, $hyperreal:expr, $gmp:expr) => {
            group.bench_function(BenchmarkId::new("hyperreal", $name), |b| {
                b.iter(|| black_box($hyperreal))
            });
            group.bench_function(BenchmarkId::new("gmp_mpfr128", $name), |b| {
                b.iter(|| black_box($gmp))
            });
        };
    }

    linear_pair!(
        "dot2_refs",
        Real::dot2_refs([&h_left[0], &h_left[1]], [&h_right[0], &h_right[1]]),
        gmp_dot(
            &[g_left[0].clone(), g_left[1].clone()],
            &[g_right[0].clone(), g_right[1].clone()],
        )
    );
    linear_pair!(
        "active_dot2_refs",
        Real::active_dot2_refs([&h_left[0], &h_left[1]], [&h_right[0], &h_right[1]]),
        gmp_dot(
            &[g_left[0].clone(), g_left[1].clone()],
            &[g_right[0].clone(), g_right[1].clone()],
        )
    );
    linear_pair!(
        "dot3_refs",
        Real::dot3_refs(
            [&h_left[0], &h_left[1], &h_left[2]],
            [&h_right[0], &h_right[1], &h_right[2]],
        ),
        gmp_dot(
            &[g_left[0].clone(), g_left[1].clone(), g_left[2].clone()],
            &[g_right[0].clone(), g_right[1].clone(), g_right[2].clone(),],
        )
    );
    linear_pair!(
        "active_dot3_refs",
        Real::active_dot3_refs(
            [&h_left[0], &h_left[1], &h_left[2]],
            [&h_right[0], &h_right[1], &h_right[2]],
        ),
        gmp_dot(
            &[g_left[0].clone(), g_left[1].clone(), g_left[2].clone()],
            &[g_right[0].clone(), g_right[1].clone(), g_right[2].clone(),],
        )
    );
    linear_pair!(
        "dot4_refs",
        Real::dot4_refs(
            [&h_left[0], &h_left[1], &h_left[2], &h_left[3]],
            [&h_right[0], &h_right[1], &h_right[2], &h_right[3]],
        ),
        gmp_dot(&g_left, &g_right)
    );
    linear_pair!(
        "active_dot4_refs",
        Real::active_dot4_refs(
            [&h_left[0], &h_left[1], &h_left[2], &h_left[3]],
            [&h_right[0], &h_right[1], &h_right[2], &h_right[3]],
        ),
        gmp_dot(&g_left, &g_right)
    );
    linear_pair!(
        "linear_combination3_refs",
        Real::linear_combination3_refs(
            [&h_left[0], &h_left[1], &h_left[2]],
            [&h_right[0], &h_right[1], &h_right[2]],
        ),
        gmp_dot(
            &[g_left[0].clone(), g_left[1].clone(), g_left[2].clone()],
            &[g_right[0].clone(), g_right[1].clone(), g_right[2].clone(),],
        )
    );
    linear_pair!(
        "active_linear_combination3_refs",
        Real::active_linear_combination3_refs(
            [&h_left[0], &h_left[1], &h_left[2]],
            [&h_right[0], &h_right[1], &h_right[2]],
        ),
        gmp_dot(
            &[g_left[0].clone(), g_left[1].clone(), g_left[2].clone()],
            &[g_right[0].clone(), g_right[1].clone(), g_right[2].clone(),],
        )
    );
    linear_pair!(
        "linear_combination4_refs",
        Real::linear_combination4_refs(
            [&h_left[0], &h_left[1], &h_left[2], &h_left[3]],
            [&h_right[0], &h_right[1], &h_right[2], &h_right[3]],
        ),
        gmp_dot(&g_left, &g_right)
    );
    linear_pair!(
        "active_linear_combination4_refs",
        Real::active_linear_combination4_refs(
            [&h_left[0], &h_left[1], &h_left[2], &h_left[3]],
            [&h_right[0], &h_right[1], &h_right[2], &h_right[3]],
        ),
        gmp_dot(&g_left, &g_right)
    );

    let offset = real(0.5);
    let g_offset = gmp(0.5);
    linear_pair!(
        "affine_combination3_refs",
        Real::affine_combination3_refs(
            [&h_left[0], &h_left[1], &h_left[2]],
            [&h_right[0], &h_right[1], &h_right[2]],
            &offset,
        ),
        gmp_dot(
            &[g_left[0].clone(), g_left[1].clone(), g_left[2].clone()],
            &[g_right[0].clone(), g_right[1].clone(), g_right[2].clone(),],
        ) + &g_offset
    );
    linear_pair!(
        "affine_combination4_refs",
        Real::affine_combination4_refs(
            [&h_left[0], &h_left[1], &h_left[2], &h_left[3]],
            [&h_right[0], &h_right[1], &h_right[2], &h_right[3]],
            &offset,
        ),
        gmp_dot(&g_left, &g_right) + &g_offset
    );
    linear_pair!(
        "signed_product_sum",
        Real::signed_product_sum(
            [true, false],
            [[&h_left[0], &h_right[0]], [&h_left[1], &h_right[1]]],
        ),
        g_left[0].clone() * &g_right[0] - g_left[1].clone() * &g_right[1]
    );
    linear_pair!(
        "active_signed_product_sum",
        Real::active_signed_product_sum(
            [true, false],
            [[&h_left[0], &h_right[0]], [&h_left[1], &h_right[1]]],
        ),
        g_left[0].clone() * &g_right[0] - g_left[1].clone() * &g_right[1]
    );

    let h_coeffs = [real(1.0), real(-2.0), real(3.0), real(-4.0)];
    let g_coeffs = [gmp(1.0), gmp(-2.0), gmp(3.0), gmp(-4.0)];
    let h_x = real(0.75);
    let g_x = gmp(0.75);
    group.bench_function(BenchmarkId::new("hyperreal", "eval_poly"), |b| {
        b.iter(|| black_box(Real::eval_poly(&h_coeffs, &h_x)))
    });
    let horner = || {
        g_coeffs
            .iter()
            .rev()
            .fold(gmp(0.0), |acc, coefficient| acc * &g_x + coefficient)
    };
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "eval_poly"), |b| {
        b.iter(|| black_box(horner()))
    });

    // 1 - 2x + 3x² - 4x³ = -1/2 at 3/4. A positive scale preserves its sign.
    let scaled_sign = || Real::eval_poly_up_to_positive_scale(&h_coeffs, &h_x).immediate_sign();
    assert_eq!(scaled_sign(), Some(hyperreal::RealSign::Negative));
    assert_eq!(horner(), -0.5);
    linear_pair!(
        "eval_poly_up_to_positive_scale",
        scaled_sign(),
        horner().cmp0()
    );

    let h_den_coeffs = [real(1.0), real(0.5), real(0.25)];
    let g_den_coeffs = [gmp(1.0), gmp(0.5), gmp(0.25)];
    linear_pair!(
        "eval_rational_poly",
        Real::eval_rational_poly(&h_coeffs, &h_den_coeffs, &h_x).unwrap(),
        {
            let numerator = g_coeffs
                .iter()
                .rev()
                .fold(gmp(0.0), |acc, coefficient| acc * &g_x + coefficient);
            let denominator = g_den_coeffs
                .iter()
                .rev()
                .fold(gmp(0.0), |acc, coefficient| acc * &g_x + coefficient);
            numerator / denominator
        }
    );

    group.finish();
}

/// Register collections, statistics, exact constructions and conversion partners.
///
/// Rows include constants, sums/means/sample deviation, affine/interpolated points,
/// line intersections and conversions of 3/4. The `sum_results` pair
/// clones four owned, successful terms and folds from zero. The inputs,
/// partial sums and total 1/2 are exactly representable in both backends.
/// This exercises the short success path only. The rounded binary64 row
/// constructs the midpoint above one exactly in both backends before
/// timing the nearest-even conversion. The binary32 input sits 2⁻⁹⁰ above
/// its midpoint. Both backends retain this displacement exactly. A binary64
/// intermediate would discard it and select the lower neighbor.
/// The 2D parameterized point rows retain both the ratio and the point.
/// Before timing, compare the native result to exact fractions and
/// require each MPFR component to have absolute error at most 2⁻¹²⁴.
/// The non-dyadic line-intersection partner rounds its rational
/// coordinates to MPFR before arithmetic, changing
/// input fidelity. Even dyadic-input quotients/intersections need not have dyadic
/// outputs; an exact rational result and a rounded point have different contracts.
///
/// The local pair macro measures expressions as written without validating common
/// semantics. The MPFR exact-binary64 partner checks that the finite conversion
/// equals its input point. Numeric min/max/finiteness apply to the rounded points.
/// Prepared data is reused; clones/conversions spelled inside ordinary iteration
/// and all returned-output drops remain timed.
fn bench_real_collection_and_conversion_api(c: &mut Criterion) {
    let mut group = c.benchmark_group("gmp_real_collection_and_conversion_api");
    let pi = Real::pi();
    let fixed = || black_box(&pi).try_fixed_decimal(12, -128).unwrap();
    assert_eq!(fixed(), "3.141592653590");
    group.bench_function(BenchmarkId::new("hyperreal", "try_fixed_decimal"), |b| {
        b.iter(fixed)
    });
    let hyperreal_values = [real(1.25), real(-3.5), real(0.75), real(2.0)];
    let gmp_values = [gmp(1.25), gmp(-3.5), gmp(0.75), gmp(2.0)];

    /// Register collection/conversion expressions under backend labels without normalizing their contracts.
    /// Both ordinary iterations time the expressions as written and their output destruction.
    macro_rules! pair {
        ($name:literal, $hyperreal:expr, $gmp:expr) => {
            group.bench_function(BenchmarkId::new("hyperreal", $name), |b| {
                b.iter(|| black_box($hyperreal))
            });
            group.bench_function(BenchmarkId::new("gmp_mpfr128", $name), |b| {
                b.iter(|| black_box($gmp))
            });
        };
    }

    pair!("zero", Real::zero(), gmp(0.0));
    pair!("one", Real::one(), gmp(1.0));
    pair!("new_rational", Real::new(rational(7, 4)), gmp(7.0) / 4);
    pair!(
        "integer_bigint",
        Real::integer(BigInt::from(1_u64) << 160),
        Float::with_val(GMP_PRECISION, rug::Integer::from(1) << 160)
    );
    pair!(
        "pi",
        Real::pi(),
        Float::with_val(GMP_PRECISION, Constant::Pi)
    );
    pair!("e", Real::e(), gmp(1.0).exp());
    pair!(
        "tau",
        Real::tau(),
        Float::with_val(GMP_PRECISION, Constant::Pi) * 2
    );

    group.bench_function(BenchmarkId::new("hyperreal", "sum_owned"), |b| {
        b.iter(|| black_box(Real::sum_owned(hyperreal_values.clone())))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "sum_owned"), |b| {
        b.iter(|| black_box(gmp_sum(&gmp_values)))
    });
    let sum_results = || Real::sum_results(hyperreal_values.iter().cloned().map(Ok::<_, ()>));
    let mpfr_sum_results = || {
        gmp_values
            .iter()
            .cloned()
            .map(Ok::<_, ()>)
            .try_fold(gmp(0.0), |sum, term| Ok::<_, ()>(sum + term?))
    };
    assert_eq!(sum_results(), Ok(real(0.5)));
    assert_eq!(mpfr_sum_results(), Ok(gmp(0.5)));
    pair!("sum_results", sum_results(), mpfr_sum_results());
    group.bench_function(BenchmarkId::new("hyperreal", "sum_refs"), |b| {
        b.iter(|| black_box(Real::sum_refs(hyperreal_values.iter())))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "sum_refs"), |b| {
        b.iter(|| black_box(gmp_sum(&gmp_values)))
    });
    group.bench_function(BenchmarkId::new("hyperreal", "mean"), |b| {
        b.iter(|| black_box(Real::mean(&hyperreal_values).unwrap()))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "mean"), |b| {
        b.iter(|| black_box(gmp_sum(&gmp_values) / 4))
    });
    group.bench_function(BenchmarkId::new("hyperreal", "sample_stddev"), |b| {
        b.iter(|| black_box(Real::sample_stddev(&hyperreal_values).unwrap()))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "sample_stddev"), |b| {
        b.iter(|| {
            let mean = gmp_sum(&gmp_values) / 4;
            let variance: Float = gmp_values.iter().fold(gmp(0.0), |sum, value| {
                let delta: Float = value.clone() - &mean;
                sum + delta.clone() * delta
            }) / 3;
            black_box(variance.sqrt())
        })
    });

    let origin = real(1.25);
    let t = real(0.75);
    let delta = real(-3.5);
    let g_origin = gmp(1.25);
    let g_t = gmp(0.75);
    let g_delta = gmp(-3.5);
    group.bench_function(BenchmarkId::new("hyperreal", "affine"), |b| {
        b.iter(|| black_box(Real::affine(&origin, &t, &delta)))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "affine"), |b| {
        b.iter(|| black_box(g_origin.clone() + g_t.clone() * &g_delta))
    });

    let point_origin = [real(1.25), real(-2.5)];
    let point_delta = [real(-3.5), real(4.25)];
    let parameter_numerator = real(0.75);
    let parameter_denominator = real(1.25);
    let g_point_origin = [gmp(1.25), gmp(-2.5)];
    let g_point_delta = [gmp(-3.5), gmp(4.25)];
    let g_parameter_numerator = gmp(0.75);
    let g_parameter_denominator = gmp(1.25);
    group.bench_function(
        BenchmarkId::new("hyperreal", "exact_rational_quotient_known_dyadic"),
        |b| {
            b.iter(|| {
                black_box(
                    Real::exact_rational_quotient_known_dyadic(
                        &parameter_numerator,
                        &parameter_denominator,
                    )
                    .unwrap(),
                )
            })
        },
    );
    group.bench_function(
        BenchmarkId::new("gmp_mpfr128", "exact_rational_quotient_known_dyadic"),
        |b| b.iter(|| black_box(g_parameter_numerator.clone() / &g_parameter_denominator)),
    );
    let native_point = || {
        Real::exact_rational_parameterized_point2_known_dyadic(
            point_origin.each_ref(),
            point_delta.each_ref(),
            &parameter_numerator,
            &parameter_denominator,
        )
        .unwrap()
    };
    let mpfr_point = || {
        let parameter = g_parameter_numerator.clone() / &g_parameter_denominator;
        let point = [
            g_point_origin[0].clone() + &parameter * &g_point_delta[0],
            g_point_origin[1].clone() + &parameter * &g_point_delta[1],
        ];
        (parameter, point)
    };
    // Both rows must materialize the parameter as well as the coordinates.
    // The small dyadic inputs give (3/5, -17/20, 1/20) before MPFR rounding.
    let (t, [x, y]) = native_point();
    assert_eq!(
        [t, x, y],
        [rational(3, 5), rational(-17, 20), rational(1, 20)].map(Real::new)
    );
    let (t, [x, y]) = mpfr_point();
    for (actual, expected) in [t, x, y].into_iter().zip([
        gmp_rational(3, 5),
        gmp_rational(-17, 20),
        gmp_rational(1, 20),
    ]) {
        let error = actual.to_rational().unwrap() - expected;
        assert!(error.abs() <= (GmpRational::from(1) >> 124_u32));
    }
    pair!(
        "exact_rational_parameterized_point2_known_dyadic",
        native_point(),
        mpfr_point()
    );

    let point3_start = [real(1.25), real(-2.5), real(0.375)];
    let point3_end = [real(-2.25), real(1.75), real(5.125)];
    let g_point3_start = [gmp(1.25), gmp(-2.5), gmp(0.375)];
    let g_point3_end = [gmp(-2.25), gmp(1.75), gmp(5.125)];
    group.bench_function(
        BenchmarkId::new(
            "hyperreal",
            "exact_rational_interpolate_point3_known_dyadic",
        ),
        |b| {
            b.iter(|| {
                black_box(
                    Real::exact_rational_interpolate_point3_known_dyadic(
                        [&point3_start[0], &point3_start[1], &point3_start[2]],
                        [&point3_end[0], &point3_end[1], &point3_end[2]],
                        &parameter_numerator,
                        &parameter_denominator,
                    )
                    .unwrap(),
                )
            })
        },
    );
    group.bench_function(
        BenchmarkId::new(
            "gmp_mpfr128",
            "exact_rational_interpolate_point3_known_dyadic",
        ),
        |b| {
            b.iter(|| {
                let parameter = g_parameter_numerator.clone() / &g_parameter_denominator;
                black_box(std::array::from_fn::<_, 3, _>(|index| {
                    let mut coordinate = g_point3_end[index].clone() - &g_point3_start[index];
                    coordinate *= &parameter;
                    coordinate += &g_point3_start[index];
                    coordinate
                }))
            })
        },
    );

    let first_start = [real(-7.25), real(-2.5)];
    let first_end = [real(9.5), real(6.75)];
    let second_start = [real(-3.0), real(8.125)];
    let second_end = [real(8.75), real(-5.5)];
    let g_first_start = [gmp(-7.25), gmp(-2.5)];
    let g_first_end = [gmp(9.5), gmp(6.75)];
    let g_second_start = [gmp(-3.0), gmp(8.125)];
    let g_second_end = [gmp(8.75), gmp(-5.5)];
    group.bench_function(
        BenchmarkId::new(
            "hyperreal",
            "exact_rational_line_intersection2_known_dyadic",
        ),
        |b| {
            b.iter(|| {
                black_box(
                    Real::exact_rational_line_intersection2_known_dyadic(
                        [&first_start[0], &first_start[1]],
                        [&first_end[0], &first_end[1]],
                        [&second_start[0], &second_start[1]],
                        [&second_end[0], &second_end[1]],
                    )
                    .unwrap(),
                )
            })
        },
    );
    group.bench_function(
        BenchmarkId::new(
            "gmp_mpfr128",
            "exact_rational_line_intersection2_known_dyadic",
        ),
        |b| {
            b.iter(|| {
                let rx = g_first_end[0].clone() - &g_first_start[0];
                let ry = g_first_end[1].clone() - &g_first_start[1];
                let sx = g_second_end[0].clone() - &g_second_start[0];
                let sy = g_second_end[1].clone() - &g_second_start[1];
                let qx = g_second_start[0].clone() - &g_first_start[0];
                let qy = g_second_start[1].clone() - &g_first_start[1];
                let denominator = rx.clone() * &sy - ry.clone() * &sx;
                let first_parameter = (qx.clone() * &sy - qy.clone() * &sx) / &denominator;
                let second_parameter = (qx * &ry - qy * &rx) / denominator;
                black_box((
                    first_parameter.clone(),
                    second_parameter,
                    [
                        g_first_start[0].clone() + &first_parameter * rx,
                        g_first_start[1].clone() + first_parameter * ry,
                    ],
                ))
            })
        },
    );

    let exact = |numerator, denominator| Real::new(rational(numerator, denominator));
    let g_exact =
        |numerator: i32, denominator: i32| Float::with_val(GMP_PRECISION, numerator) / denominator;
    let exact_first_start = [exact(-22, 3), exact(-13, 5)];
    let exact_first_end = [exact(47, 5), exact(27, 4)];
    let exact_second_start = [exact(-19, 6), exact(65, 8)];
    let exact_second_end = [exact(35, 4), exact(-11, 2)];
    let g_exact_first_start = [g_exact(-22, 3), g_exact(-13, 5)];
    let g_exact_first_end = [g_exact(47, 5), g_exact(27, 4)];
    let g_exact_second_start = [g_exact(-19, 6), g_exact(65, 8)];
    let g_exact_second_end = [g_exact(35, 4), g_exact(-11, 2)];
    group.bench_function(
        BenchmarkId::new(
            "hyperreal",
            "exact_rational_line_intersection2_point_known_exact",
        ),
        |b| {
            b.iter(|| {
                black_box(
                    Real::exact_rational_line_intersection2_point_known_exact(
                        [&exact_first_start[0], &exact_first_start[1]],
                        [&exact_first_end[0], &exact_first_end[1]],
                        [&exact_second_start[0], &exact_second_start[1]],
                        [&exact_second_end[0], &exact_second_end[1]],
                    )
                    .unwrap(),
                )
            })
        },
    );
    group.bench_function(
        BenchmarkId::new(
            "gmp_mpfr128",
            "exact_rational_line_intersection2_point_known_exact",
        ),
        |b| {
            b.iter(|| {
                let rx = g_exact_first_end[0].clone() - &g_exact_first_start[0];
                let ry = g_exact_first_end[1].clone() - &g_exact_first_start[1];
                let sx = g_exact_second_end[0].clone() - &g_exact_second_start[0];
                let sy = g_exact_second_end[1].clone() - &g_exact_second_start[1];
                let qx = g_exact_second_start[0].clone() - &g_exact_first_start[0];
                let qy = g_exact_second_start[1].clone() - &g_exact_first_start[1];
                let denominator = rx.clone() * &sy - ry.clone() * &sx;
                let parameter = (qx * &sy - qy * &sx) / denominator;
                black_box([
                    g_exact_first_start[0].clone() + &parameter * rx,
                    g_exact_first_start[1].clone() + parameter * ry,
                ])
            })
        },
    );

    let value = real(0.75);
    let g_value = gmp(0.75);
    let half_ulp32 = 2_f64.powi(-24);
    let step = 2_f64.powi(-90);
    let above = Real::one() + real(half_ulp32) + real(step);
    let g_above = gmp(1.0) + gmp(half_ulp32) + gmp(step);
    assert_eq!(above.to_f32_rounded(-128).unwrap(), 1_f32.next_up());
    assert_eq!(g_above.to_f32(), 1_f32.next_up());
    assert_eq!(g_above.to_f64() as f32, 1.0);
    pair!(
        "to_f32_rounded",
        above.to_f32_rounded(-128).unwrap(),
        g_above.to_f32()
    );
    let half_ulp = f64::EPSILON / 2.0;
    let midpoint = Real::one() + real(half_ulp);
    let g_midpoint = gmp(1.0) + gmp(half_ulp);
    assert_eq!(midpoint.to_f64_rounded(-128).unwrap(), 1.0);
    assert_eq!(g_midpoint.to_f64(), 1.0);
    pair!(
        "to_f64_rounded",
        midpoint.to_f64_rounded(-128).unwrap(),
        g_midpoint.to_f64()
    );
    group.bench_function(BenchmarkId::new("hyperreal", "to_f64_lossy"), |b| {
        b.iter(|| black_box(value.to_f64_lossy().unwrap()))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "to_f64_lossy"), |b| {
        b.iter(|| black_box(g_value.to_f64()))
    });
    group.bench_function(BenchmarkId::new("hyperreal", "to_f32_lossy"), |b| {
        b.iter(|| black_box(value.to_f32_lossy().unwrap()))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "to_f32_lossy"), |b| {
        b.iter(|| black_box(g_value.to_f32()))
    });
    group.bench_function(BenchmarkId::new("hyperreal", "inverse_ref"), |b| {
        b.iter(|| black_box(value.inverse_ref().unwrap()))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "inverse_ref"), |b| {
        b.iter(|| black_box(g_value.clone().recip()))
    });
    pair!("is_integer", value.is_integer(), g_value.is_integer());
    pair!("is_finite", value.is_finite(), g_value.is_finite());
    pair!(
        "to_f64_exact_dyadic",
        value.to_f64_exact_dyadic(),
        gmp_float_exact_f64(&g_value)
    );
    let other = real(-3.5);
    let g_other = gmp(-3.5);
    pair!(
        "min_until",
        value
            .min_until(&other, Real::DEFAULT_COMPARISON_FLOOR)
            .unwrap()
            .clone(),
        g_value.clone().min(&g_other)
    );
    pair!(
        "max_until",
        value
            .max_until(&other, Real::DEFAULT_COMPARISON_FLOOR)
            .unwrap()
            .clone(),
        g_value.clone().max(&g_other)
    );

    group.finish();
}

/// Register native evaluated approximations beside MPFR point operations and queries.
///
/// Most native rows construct an operation and request an integer at absolute
/// precision -128; partners return 128-significand-bit points. Unary macros use
/// exact quarter inputs; the custom macro converts its ratio through f64 on the
/// MPFR side (current uses are dyadic). Input clones and output drops are timed,
/// while shared source/constants may already be warm. No numeric oracle is checked.
///
/// The quantile row uses native Phi(2) and a binary seed near two, versus a rounded
/// Phi(2) passed through eight Newton steps. Comparison/sign/zero rows use fixed
/// rational inputs; MPFR predicates on rounded values are not general certified
/// real predicates. Constant partners merely clone precomputed Float values,
/// whereas native partners request approximation from retained constants.
fn bench_computable_api(c: &mut Criterion) {
    let mut group = c.benchmark_group("gmp_computable_api_p128");

    /// Build native numerator/4 inputs and matching binary64-imported MPFR quarters before timing.
    /// Time operation construction plus native approx(-128), or the rounded Float operation, including clones/drops.
    macro_rules! unary {
        ($name:literal, $input:expr, $hyper:ident, $gmp:ident) => {{
            let hyperreal_input = Computable::rational(rational($input, 4));
            group.bench_function(BenchmarkId::new("hyperreal", $name), |b| {
                b.iter(|| black_box(hyperreal_input.clone().$hyper().approx(-128)))
            });
            let gmp_input = gmp(f64::from($input) / 4.0);
            group.bench_function(BenchmarkId::new("gmp_mpfr128", $name), |b| {
                b.iter(|| black_box(gmp_input.clone().$gmp()))
            });
        }};
    }

    /// Pair a native exact ratio with an MPFR ratio imported through f64 division.
    /// Non-dyadic future inputs can differ before evaluation; current fixtures use quarters.
    /// Time the supplied operation and native approx(-128) without comparing outputs.
    macro_rules! unary_custom {
        ($name:literal, $numerator:expr, $denominator:expr, $hyperreal:expr, $gmp:expr) => {{
            let hyperreal_input = Computable::rational(rational($numerator, $denominator));
            group.bench_function(BenchmarkId::new("hyperreal", $name), |b| {
                b.iter(|| {
                    let input = hyperreal_input.clone();
                    black_box(($hyperreal)(input).approx(-128))
                })
            });
            let gmp_input = gmp($numerator as f64 / $denominator as f64);
            group.bench_function(BenchmarkId::new("gmp_mpfr128", $name), |b| {
                b.iter(|| {
                    let input = gmp_input.clone();
                    black_box(($gmp)(input))
                })
            });
        }};
    }

    unary!("sqrt", 3, sqrt, sqrt);
    unary!("inverse", 3, inverse, recip);
    unary!("exp", 3, exp, exp);
    unary!("expm1", 3, expm1, exp_m1);
    unary!("ln", 7, ln, ln);
    unary!("sin", 3, sin, sin);
    unary!("cos", 3, cos, cos);
    unary!("tan", 3, tan, tan);
    unary!("asin", 3, asin, asin);
    unary!("acos", 3, acos, acos);
    unary!("atan", 3, atan, atan);
    unary!("asinh", 3, asinh, asinh);
    unary!("acosh", 7, acosh, acosh);
    unary!("atanh", 3, atanh, atanh);
    unary!("erf", 3, erf, erf);
    unary!("erfc", 3, erfc, erfc);
    unary_custom!("erfcx", 3, 4, Computable::erfcx, |x: Float| (x.clone()
        * &x)
        .exp()
        * x.erfc());
    unary_custom!("pnorm", 3, 4, Computable::pnorm, gmp_standard_normal_cdf);
    unary_custom!("dnorm", 3, 4, Computable::dnorm, gmp_standard_normal_pdf);
    unary_custom!(
        "normal_sf",
        3,
        4,
        Computable::normal_sf,
        gmp_standard_normal_sf
    );
    unary_custom!("log_pnorm", -6, 4, Computable::log_pnorm, |x: Float| {
        gmp_standard_normal_cdf(x).ln()
    });
    unary_custom!(
        "log_normal_sf",
        6,
        4,
        Computable::log_normal_sf,
        |x: Float| gmp_standard_normal_sf(x).ln()
    );
    unary_custom!("log_dnorm", 6, 4, Computable::log_dnorm, |x: Float| {
        gmp_standard_normal_pdf(x).ln()
    });

    let h_lhs = Computable::rational(rational(3, 4));
    let h_rhs = Computable::rational(rational(7, 4));
    let g_lhs = gmp(0.75);
    let g_rhs = gmp(1.75);
    /// Register written native expressions followed by approx(-128), paired with MPFR expressions.
    /// The name also covers unary negate/square; no common result or precision contract is enforced.
    macro_rules! binary {
        ($name:literal, $hyperreal:expr, $gmp:expr) => {
            group.bench_function(BenchmarkId::new("hyperreal", $name), |b| {
                b.iter(|| black_box(($hyperreal).approx(-128)))
            });
            group.bench_function(BenchmarkId::new("gmp_mpfr128", $name), |b| {
                b.iter(|| black_box($gmp))
            });
        };
    }
    binary!("negate", h_lhs.clone().negate(), -g_lhs.clone());
    binary!("square", h_lhs.clone().square(), g_lhs.clone().square());
    binary!(
        "multiply",
        h_lhs.clone().multiply(h_rhs.clone()),
        g_lhs.clone() * &g_rhs
    );
    binary!(
        "add",
        h_lhs.clone().add(h_rhs.clone()),
        g_lhs.clone() + &g_rhs
    );
    binary!(
        "atan2",
        h_lhs
            .clone()
            .atan2(h_rhs.clone(), Computable::DEFAULT_ATAN2_FLOOR)
            .unwrap(),
        g_lhs.clone().atan2(&g_rhs)
    );

    group.bench_function(BenchmarkId::new("hyperreal", "normal_interval"), |b| {
        b.iter(|| black_box(Computable::normal_interval(h_lhs.clone(), h_rhs.clone()).approx(-128)))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "normal_interval"), |b| {
        b.iter(|| {
            black_box(
                gmp_standard_normal_cdf(g_rhs.clone()) - gmp_standard_normal_cdf(g_lhs.clone()),
            )
        })
    });

    let h_quantile_probability = Computable::rational(Rational::new(2)).pnorm();
    let quantile_seed = BigInt::from((1.9999_f64 * f64::from(1_u32 << 13)).round() as i64);
    let g_quantile_probability = gmp_standard_normal_cdf(gmp(2.0));
    group.bench_function(BenchmarkId::new("hyperreal", "normal_quantile"), |b| {
        b.iter(|| {
            black_box(
                Computable::normal_quantile(
                    h_quantile_probability.clone(),
                    quantile_seed.clone(),
                    -13,
                )
                .approx(-128),
            )
        })
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "normal_quantile"), |b| {
        b.iter(|| black_box(gmp_standard_normal_quantile(g_quantile_probability.clone())))
    });

    group.bench_function(BenchmarkId::new("hyperreal", "try_compare_to"), |b| {
        b.iter(|| black_box(h_lhs.try_compare_to(&h_rhs)))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "try_compare_to"), |b| {
        b.iter(|| black_box(g_lhs.partial_cmp(&g_rhs)))
    });
    group.bench_function(BenchmarkId::new("hyperreal", "compare_absolute"), |b| {
        b.iter(|| black_box(h_lhs.compare_absolute(&h_rhs, -128)))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "compare_absolute"), |b| {
        b.iter(|| black_box(g_lhs.partial_cmp(&g_rhs).unwrap()))
    });
    group.bench_function(
        BenchmarkId::new("hyperreal", "sign_until_floor_2000"),
        |b| b.iter(|| black_box(h_lhs.sign_until(-2000))),
    );
    group.bench_function(
        BenchmarkId::new("gmp_mpfr128", "sign_until_floor_2000"),
        |b| b.iter(|| black_box(Some(g_lhs.cmp0()))),
    );
    group.bench_function(BenchmarkId::new("hyperreal", "sign_until"), |b| {
        b.iter(|| black_box(h_lhs.sign_until(-128)))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "sign_until"), |b| {
        b.iter(|| black_box(Some(g_lhs.cmp0())))
    });
    group.bench_function(BenchmarkId::new("hyperreal", "zero_status"), |b| {
        b.iter(|| black_box(h_lhs.zero_status()))
    });
    group.bench_function(BenchmarkId::new("gmp_mpfr128", "zero_status"), |b| {
        b.iter(|| black_box(g_lhs == 0))
    });

    for (name, hyperreal, gmp_mpfr) in [
        (
            "pi",
            Computable::pi(),
            Float::with_val(GMP_PRECISION, Constant::Pi),
        ),
        (
            "e",
            Computable::e(),
            Float::with_val(GMP_PRECISION, 1).exp(),
        ),
        (
            "tau",
            Computable::tau(),
            Float::with_val(GMP_PRECISION, Constant::Pi) * 2,
        ),
    ] {
        group.bench_function(BenchmarkId::new("hyperreal", name), |b| {
            b.iter(|| black_box(hyperreal.clone().approx(-128)))
        });
        group.bench_function(BenchmarkId::new("gmp_mpfr128", name), |b| {
            b.iter(|| black_box(gmp_mpfr.clone()))
        });
    }

    group.finish();
}

/// Compare completed integer multiply/divide kernels and conversion-inclusive paths.
///
/// At bit sizes 4096, 16384 and 65536, operands are 2^bits-159 and 2^bits-173;
/// the dividend is `(left << bits)+right`. Inputs are prepared outside timing.
/// Direct GMP rows explicitly complete borrowed arithmetic with Integer::from.
/// Roundtrip rows serialize num magnitudes to little-endian bytes, import GMP,
/// compute, export bytes and reconstruct BigUint inside timing. Result/temporary
/// destruction is also timed. No cross-backend equality assertion is made here.
fn bench_magnitude_backend_algorithms(c: &mut Criterion) {
    let mut group = c.benchmark_group("gmp_magnitude_algorithms");
    for bits in [4096_usize, 16_384, 65_536] {
        let num_left = (BigUint::from(1_u8) << bits) - 159_u8;
        let num_right = (BigUint::from(1_u8) << bits) - 173_u8;
        let gmp_left = (Integer::from(1) << bits) - 159;
        let gmp_right = (Integer::from(1) << bits) - 173;
        group.bench_function(BenchmarkId::new("num_bigint_mul", bits), |b| {
            b.iter(|| black_box(black_box(&num_left) * black_box(&num_right)))
        });
        group.bench_function(BenchmarkId::new("gmp_mul", bits), |b| {
            b.iter(|| black_box(Integer::from(black_box(&gmp_left) * black_box(&gmp_right))))
        });
        group.bench_function(BenchmarkId::new("gmp_roundtrip_mul", bits), |b| {
            b.iter(|| {
                let left_bytes = black_box(&num_left).to_bytes_le();
                let right_bytes = black_box(&num_right).to_bytes_le();
                let left = Integer::from_digits(&left_bytes, Order::Lsf);
                let right = Integer::from_digits(&right_bytes, Order::Lsf);
                let product = left * right;
                black_box(BigUint::from_bytes_le(&product.to_digits(Order::Lsf)))
            })
        });

        let num_dividend = (&num_left << bits) + &num_right;
        let gmp_dividend = (Integer::from(&gmp_left) << bits) + &gmp_right;
        group.bench_function(BenchmarkId::new("num_bigint_div", bits), |b| {
            b.iter(|| black_box(black_box(&num_dividend) / black_box(&num_right)))
        });
        group.bench_function(BenchmarkId::new("gmp_div", bits), |b| {
            b.iter(|| {
                black_box(Integer::from(
                    black_box(&gmp_dividend) / black_box(&gmp_right),
                ))
            })
        });
        group.bench_function(BenchmarkId::new("gmp_roundtrip_div", bits), |b| {
            b.iter(|| {
                let dividend_bytes = black_box(&num_dividend).to_bytes_le();
                let divisor_bytes = black_box(&num_right).to_bytes_le();
                let dividend = Integer::from_digits(&dividend_bytes, Order::Lsf);
                let divisor = Integer::from_digits(&divisor_bytes, Order::Lsf);
                let quotient = dividend / divisor;
                black_box(BigUint::from_bytes_le(&quotient.to_digits(Order::Lsf)))
            })
        });
    }
    group.finish();
}

/// Configure one Criterion runner from the command line. Run the eight numeric groups
/// in registration order, then pass their stored estimates to the report callback.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_rational_api(&mut criterion);
    bench_real_arithmetic_api(&mut criterion);
    bench_real_elementary_api(&mut criterion);
    bench_real_derived_api(&mut criterion);
    bench_real_linear_algebra_api(&mut criterion);
    bench_real_collection_and_conversion_api(&mut criterion);
    bench_computable_api(&mut criterion);
    bench_magnitude_backend_algorithms(&mut criterion);
    benchmark_report::finish_benchmark_report(&mut criterion);
}

/// Run the suite and emit Criterion’s final summary under the same command-line settings.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
