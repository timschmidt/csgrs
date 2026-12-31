//! Independent directed references for increasing functions at finite rational inputs.
use rug::{Float, Rational, float::Round};
use std::cmp::Ordering;

/// Scale GMP rationals onto the binary output grid and back.
#[path = "grid_oracle.rs"]
mod grid_oracle;
use grid_oracle::bounds;
/// Convert signed mantissas and binary exponents without floating-point rounding.
pub use grid_oracle::q;
/// Check the grid decision before comparing any production endpoint.
#[path = "point_grid.rs"]
mod point_grid;
/// Report why the reference could not determine a grid expectation.
pub use point_grid::GridError;
/// Resolve a point or limiting value from independently derived rational bounds.
pub use point_grid::resolve;

/// Resolve both extrema of an ordered rational interval. Evaluate a singleton
/// only once. Round the argument and function in the same direction on each side.
/// The function must be increasing and finite throughout the 4096-bit MPFR
/// argument bracket. Nonfinite values fail the fixture. Return an error for
/// reversed inputs or unresolved grid bounds. Use a materializable grid.
pub fn range(
    a: &Rational,
    b: &Rational,
    precision: i32,
    function: fn(&mut Float, Round) -> Ordering,
) -> Result<(Rational, Rational), GridError> {
    if a > b {
        return Err(GridError::Reversed);
    }
    crate::mpfr_cache::cleanup_on_thread_exit();
    let point = |x: &Rational| {
        let evaluate = |direction| {
            let (mut value, _) = Float::with_val_round(4096, x, direction);
            assert!(value.is_finite());
            function(&mut value, direction);
            value.to_rational().unwrap()
        };
        resolve((evaluate(Round::Down), evaluate(Round::Up)), precision)
    };
    let lower = point(a)?;
    Ok(if a == b {
        lower
    } else {
        (lower.0, point(b)?.1)
    })
}
