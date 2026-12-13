//! Native timing fixture and six named Rust entry points for code-generation inspection.
//! The inspection script locates the unmangled symbols in an optimized executable.
//! Each takes finite, ordered endpoints on a qualified backend and returns the
//! library's validation or arithmetic error when its preconditions fail.
use hyperinterval::{F32Enclosure, F64Enclosure, IntervalError};
use std::{hint::black_box, time::Instant};

/// Enclose the reciprocal of one plus the square of the affine image
/// `-x/2 + 1/4` on the supplied binary64 interval. Propagate the first
/// construction or arithmetic error, including finite-endpoint overflow.
#[unsafe(no_mangle)]
#[inline(never)]
pub fn hyperinterval_strict_chain64(a: f64, b: f64) -> Result<F64Enclosure, IntervalError> {
    F64Enclosure::new(a, b)?
        .affine(-0.5, 0.25)?
        .square()?
        .add(&F64Enclosure::point(1.0)?)?
        .reciprocal()
}

/// Apply the same staged affine, square, addition and reciprocal operations
/// at binary32 precision, retaining each intermediate outward enclosure.
#[unsafe(no_mangle)]
#[inline(never)]
pub fn hyperinterval_strict_chain32(a: f32, b: f32) -> Result<F32Enclosure, IntervalError> {
    F32Enclosure::new(a, b)?
        .affine(-0.5, 0.25)?
        .square()?
        .add(&F32Enclosure::point(1.0)?)?
        .reciprocal()
}

/// Enclose the square root over the nonnegative portion of a binary32
/// interval and report the input's domain coverage alongside its range.
/// A strictly negative interval returns `EmptyDomain`.
#[unsafe(no_mangle)]
#[inline(never)]
pub fn hyperinterval_strict_sqrt32(
    a: f32,
    b: f32,
) -> Result<hyperinterval::RangeEnclosure<F32Enclosure>, IntervalError> {
    F32Enclosure::new(a, b)?.sqrt()
}
/// Apply the domain-aware square-root query after checked binary64 ingress.
#[unsafe(no_mangle)]
#[inline(never)]
pub fn hyperinterval_strict_sqrt64(
    a: f64,
    b: f64,
) -> Result<hyperinterval::RangeEnclosure<F64Enclosure>, IntervalError> {
    F64Enclosure::new(a, b)?.sqrt()
}

/// Emit one out-of-line surface probe per IEEE endpoint width.
macro_rules! inspect {
    ($name:ident, $interval:ident, $float:ty) => {
        /// Exercise the power, adjacent-endpoint, set-image and predicate paths.
        /// For input interval X, form a hull of X and the restricted expanded
        /// power, then subtract the negated X from that hull and divide by two.
        /// Checked operations return the first error, including an unavailable
        /// finite neighbor of an extreme endpoint.
        #[unsafe(no_mangle)]
        #[inline(never)]
        pub fn $name(a: $float, b: $float, exponent: u32) -> Result<$interval, IntervalError> {
            let x = $interval::new(a, b)?;
            let wider = $interval::new($interval::next_down(a)?, $interval::next_up(b)?)?;
            let image = x
                .checked_pow(exponent)?
                .expanded()?
                .intersection(&wider)
                .hull(&x);
            black_box((
                image.abs(),
                image.min_image(&wider),
                image.max_image(&wider),
            ));
            black_box((
                image.signs(),
                image.is_empty(),
                image.is_singleton(),
                image.lower(),
                image.upper(),
            ));
            black_box((
                image.subset_of(&wider),
                image.interior_subset_of(&wider),
                image.disjoint(&x),
                image.overlaps(&x),
                image.contains_point(a)?,
            ));
            image.sub(&x.neg())?.div(&$interval::point(2.0)?)
        }
    };
}
inspect!(hyperinterval_strict_surface32, F32Enclosure, f32);
inspect!(hyperinterval_strict_surface64, F64Enclosure, f64);

/// On qualified hosts, check the reciprocal-chain fixture at both widths and
/// exercise the four untimed surface and square-root entry points. Print layout
/// sizes on stderr and timing samples on stdout. An unqualified host exits early.
fn main() {
    if !F64Enclosure::backend_supported() {
        return;
    }
    eprintln!(
        "layout_bytes,f32={},f64={}",
        size_of::<F32Enclosure>(),
        size_of::<F64Enclosure>()
    );
    // The exact intermediate square is [0, 1/4]; reciprocal gives [4/5,1].
    let check64 = hyperinterval_strict_chain64(-0.5, 1.25).unwrap();
    let check32 = hyperinterval_strict_chain32(-0.5, 1.25).unwrap();
    assert_eq!(check64.bounds().unwrap().0.to_bits(), 0x3fe9_9999_9999_9999);
    assert_eq!(check32.bounds().unwrap().0.to_bits(), 0x3f4c_cccc);
    assert!(check64.contains_point(1.0).unwrap());
    assert!(check32.contains_point(1.0).unwrap());
    black_box(
        hyperinterval_strict_surface32(black_box(0.75), black_box(1.25), black_box(3)).unwrap(),
    );
    black_box(
        hyperinterval_strict_surface64(black_box(0.75), black_box(1.25), black_box(3)).unwrap(),
    );
    black_box(hyperinterval_strict_sqrt32(black_box(-1.0), black_box(2.0)).unwrap());
    black_box(hyperinterval_strict_sqrt64(black_box(-1.0), black_box(2.0)).unwrap());
    println!("width,sample,elapsed_ns,completed_chains,checksum");
    /// Time 16,384 chains per sample, including retrieval of both endpoints
    /// and a wrapping sum of their XORed bit patterns. Emit 30 samples per width.
    macro_rules! measure {
        ($name:ident, $width:literal) => {
            for sample in 0..30 {
                let start = Instant::now();
                let mut checksum = 0u64;
                for _ in 0..16384 {
                    let result = black_box($name(black_box(-0.5), black_box(1.25)).unwrap());
                    let (a, b) = result.bounds().unwrap();
                    checksum =
                        checksum.wrapping_add(u64::from(a.to_bits()) ^ u64::from(b.to_bits()));
                }
                println!(
                    "{},{sample},{},16384,{checksum}",
                    $width,
                    start.elapsed().as_nanos()
                );
            }
        };
    }
    measure!(hyperinterval_strict_chain32, 32);
    measure!(hyperinterval_strict_chain64, 64);
}
