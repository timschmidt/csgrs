//! MPFR point bounds plus the global Lipschitz bound and exact GMP extrema.
use hyperinterval::DyadicInterval;
use rug::{Float, Rational, float::Round};
/// Convert directed rational endpoints into exact bounds on the output grid.
#[path = "grid_oracle.rs"]
mod grid_oracle;
use grid_oracle::bounds;
/// Form exact rational arguments for sine and cosine bounds.
///
pub use grid_oracle::q;

/// Require a unique cell for each finite point before assembling the range.
#[path = "point_grid.rs"]
mod point_grid;

/// Independent quarter-turn bounds and phase-index selection.
#[path = "phase_oracle.rs"]
mod phase_oracle;
/// Bracket π/2 with directed 4096-bit MPFR values for locating extrema.
///
pub use phase_oracle::half_pi;
use phase_oracle::index;
/// Enclose the function at a rational input by evaluating the rounded MPFR input in both directions.
/// Add its exact conversion error on both sides using the unit Lipschitz bound.
/// Intersect with the unit range before deciding the tight grid cell.
fn point(x: &Rational, cosine: bool, precision: i32) -> (Rational, Rational) {
    crate::mpfr_cache::cleanup_on_thread_exit();
    let f = Float::with_val(4096, x);
    let error = (x.clone() - f.to_rational().unwrap()).abs();
    let mut lo = f.clone();
    let mut hi = f;
    if cosine {
        lo.cos_round(Round::Down);
        hi.cos_round(Round::Up);
    } else {
        lo.sin_round(Round::Down);
        hi.sin_round(Round::Up);
    }
    let lo = (lo.to_rational().unwrap() - &error).max(Rational::from(-1));
    let hi = (hi.to_rational().unwrap() + error).min(Rational::from(1));
    point_grid::resolve((lo, hi), precision).expect("sine or cosine fixture")
}
/// Combine resolved grid endpoints with all crossed quarter-turn extrema,
/// and compare each outward grid bound with the supplied finite result.
pub fn verify(result: &DyadicInterval, a: &Rational, b: &Rational, precision: i32, cosine: bool) {
    assert!(a <= b);
    let (a_lo, a_hi) = point(a, cosine, precision);
    let (b_lo, b_hi) = point(b, cosine, precision);
    let mut lo = a_lo.min(b_lo);
    let mut hi = a_hi.max(b_hi);
    let pi = half_pi();
    let left = index(a, &pi);
    let right = index(b, &pi);
    let span = right.clone() - &left;
    for step in 1..=4 {
        if span < step {
            break;
        }
        let residue = ((left.clone() + step) % 4 + 4) % 4;
        if residue == if cosine { 2 } else { 3 } {
            lo = Rational::from(-1);
        }
        if residue == if cosine { 0 } else { 1 } {
            hi = Rational::from(1);
        }
    }
    let (lo, hi) = bounds(lo, hi, precision);
    let (ra, rb, e) = result.bounds().unwrap();
    assert_eq!(
        q(ra, e),
        lo,
        "lower: [{a},{b}], p={precision}, cos={cosine}"
    );
    assert_eq!(
        q(rb, e),
        hi,
        "upper: [{a},{b}], p={precision}, cos={cosine}"
    );
}
