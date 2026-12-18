//! Shared exact view of closed split images for independent test oracles.
use hyperinterval::{DyadicInterval, ExtendedIntervalView as View, IntervalSet2};
use rug::Rational;
#[path = "grid_oracle.rs"]
/// Exact binary scale conversion and directed rational grid rounding.
mod grid_oracle;
/// Round rational component bounds outward to multiples of the requested power of two.
///
pub use grid_oracle::bounds;
/// Recover the exact rational value of a finite dyadic endpoint.
///
pub use grid_oracle::q;
/// Total ordering for rational values with the two infinite bound directions.
#[derive(Clone, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum End {
    /// Lower unbounded direction.
    Minus,
    /// Exact finite endpoint.
    Value(
        /// Value in GMP rational arithmetic.
        Rational,
    ),
    /// Upper unbounded direction.
    Plus,
}
/// Ordered lower and upper bounds of a connected source, absent for empty.
pub type Source = Option<(End, End)>;
/// Read each closed component into independent GMP bounds, preserving its order.
pub fn actual(set: &IntervalSet2<DyadicInterval>) -> Vec<(End, End)> {
    set.components()
        .iter()
        .map(|x| match x.view() {
            View::Empty => panic!("empty component"),
            View::Entire => (End::Minus, End::Plus),
            View::Finite(x) => {
                let (a, b, e) = x.bounds().unwrap();
                (End::Value(q(a, e)), End::Value(q(b, e)))
            }
            View::Below(x) => {
                let (_, b, e) = x.bounds().unwrap();
                (End::Minus, End::Value(q(b, e)))
            }
            View::Above(x) => {
                let (a, _, e) = x.bounds().unwrap();
                (End::Value(q(a, e)), End::Plus)
            }
        })
        .collect()
}
