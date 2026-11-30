//! Integer rounding shared by fixed and finite IEEE square-root enclosures.

/// Return the floor and ceiling of the nonnegative square root of any `u128`.
/// A perfect square gives a repeated endpoint. Otherwise the floor is at most
/// `2^64 − 1`, so its exact square and the incremented ceiling both fit.
pub(crate) fn integer_sqrt_bounds(value: u128) -> (u128, u128) {
    let lower = value.isqrt();
    (lower, lower + u128::from(lower * lower != value))
}

/// Exercise the entire unsigned width, including the first ceiling beyond `u64::MAX`.
#[cfg(test)]
#[test]
fn full_width_neighbors_of_the_largest_root_square() {
    let root = u128::from(u64::MAX);
    let square = root * root;
    for (input, expected) in [
        (0, (0, 0)),
        (square - 1, (root - 1, root)),
        (square, (root, root)),
        (square + 1, (root, root + 1)),
        (u128::MAX, (root, root + 1)),
    ] {
        assert_eq!(integer_sqrt_bounds(input), expected);
    }
}
