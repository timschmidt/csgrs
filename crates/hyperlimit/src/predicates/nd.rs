//! D-dimensional exact determinant predicates.
//!
//! These functions provide the predicate-owner boundary for D-dimensional
//! triangulation crates. Invalid tuples return [`crate::error::SimplexError`] before any
//! scalar work. Valid inputs yield a [`crate::PredicateOutcome`] carrying
//! the decision or its unresolved status. Object crates own the
//! combinatorics. This layer decides orientation and lifted in-sphere signs.
//!
//! Structurally rational inputs use Bareiss elimination; other inputs retain
//! a division-free exact expression whose sign is resolved under the policy.
//! Shape validation does not require a nondegenerate simplex. Neither path
//! imposes a total arithmetic-work, coefficient-size or allocation budget.

use crate::error::SimplexError;
use crate::predicate::PredicatePolicy;
use hyperreal::{Rational, Real};

use crate::predicate::{Certainty, Escalation, PredicateOutcome, RefinementNeed, Sign};
use crate::resolve::{map_outcome, resolve_real_sign_direct};

/// Decides the orientation sign of `dimension + 1` points in `dimension` space.
///
/// Columns are `points[i+1] - points[0]`, in the supplied coordinate order.
/// The origin followed by the ordered standard basis has positive sign.
/// In three dimensions this is the opposite sign to
/// [`crate::orient3`]'s last-point-anchored convention.
///
/// Returns [`SimplexError`] unless there are exactly `d + 1` vertices of
/// the same positive dimension `d`. Structurally rational inputs
/// return Exact certainty at Structural stage; other inputs use the policy's
/// scalar sign resolver. An approximate terminal sign remains qualified, and
/// an unresolved decision remains Unknown. Zero does not reject the input.
pub fn orient_d_with_policy(
    points: &[Vec<Real>],
    policy: PredicatePolicy,
) -> Result<PredicateOutcome<Sign>, SimplexError> {
    let dimension = simplex_dimension(points)?;
    if let Some(sign) = orient_d_exact_rational_sign(points, dimension) {
        crate::trace_dispatch!("hyperlimit", "orient_d", "exact-rational-bareiss");
        return Ok(PredicateOutcome::decided(
            sign,
            Certainty::Exact,
            Escalation::Structural,
        ));
    }
    let determinant = orient_d_determinant(points, dimension);
    Ok(resolve_real_sign_direct(
        &determinant,
        policy,
        RefinementNeed::RealRefinement,
    ))
}

/// Decides the lifted D-dimensional in-sphere determinant sign.
///
/// `simplex` must contain `dimension + 1` points and `query` must have the same
/// positive dimension. Rows are the simplex points in order followed by the
/// query, with layout `[x_0, ..., x_(dimension-1), ||x||², 1]`.
/// The returned sign is raw; interpreting inside/outside requires a
/// nondegenerate simplex and the caller's orientation convention.
///
/// For a nonzero [`crate::orient_d`] sign, an interior query gives that sign
/// in even dimensions and its reverse in odd dimensions. An exterior query
/// gives the opposite of the interior sign. A point on the sphere gives zero.
/// Consume both receipts before using that rule.
///
/// Shape errors return [`SimplexError`]. Structurally rational inputs give
/// Exact/Structural. Otherwise the scalar sign resolver preserves the active
/// policy's qualification or unresolved outcome. A zero determinant alone
/// does not establish existence of a unique circumsphere.
pub fn insphere_d_with_policy(
    simplex: &[Vec<Real>],
    query: &[Real],
    policy: PredicatePolicy,
) -> Result<PredicateOutcome<Sign>, SimplexError> {
    let dimension = simplex_dimension(simplex)?;
    if query.len() != dimension {
        return Err(SimplexError::QueryDimension {
            expected: dimension,
            actual: query.len(),
        });
    }
    if let Some(sign) = insphere_d_exact_rational_sign(simplex, query, dimension) {
        crate::trace_dispatch!("hyperlimit", "insphere_d", "exact-rational-bareiss");
        return Ok(PredicateOutcome::decided(
            sign,
            Certainty::Exact,
            Escalation::Structural,
        ));
    }
    let determinant = insphere_d_determinant(simplex, query, dimension);
    Ok(resolve_real_sign_direct(
        &determinant,
        policy,
        RefinementNeed::RealRefinement,
    ))
}

/// Returns whether a `dimension + 1` point set is affinely independent.
///
/// Requires the same shape as [`crate::orient_d`] and propagates [`SimplexError`].
/// Maps the orientation sign to `sign != Zero`, preserving its certainty,
/// stage and any Unknown outcome. An approximate false result is not an
/// exact proof of affine dependence; callers must consume the receipt.
pub fn affine_independent_d_with_policy(
    points: &[Vec<Real>],
    policy: PredicatePolicy,
) -> Result<PredicateOutcome<bool>, SimplexError> {
    Ok(map_outcome(orient_d_with_policy(points, policy)?, |sign| {
        sign != Sign::Zero
    }))
}

/// Infer a positive dimension from the first vertex, then validate arity
/// and all remaining widths before inspecting any coordinate values.
fn simplex_dimension(points: &[Vec<Real>]) -> Result<usize, SimplexError> {
    let dimension = points.first().ok_or(SimplexError::Empty)?.len();
    if dimension == 0 {
        return Err(SimplexError::ZeroDimension);
    }
    if points.len() != dimension + 1 {
        return Err(SimplexError::VertexCount {
            expected: dimension + 1,
            actual: points.len(),
        });
    }
    for (vertex, point) in points.iter().enumerate().skip(1) {
        if point.len() != dimension {
            return Err(SimplexError::VertexDimension {
                vertex,
                expected: dimension,
                actual: point.len(),
            });
        }
    }
    Ok(dimension)
}

/// Builds the rational edge-column matrix and returns its Bareiss sign.
///
/// Assumes validated shape. Copies canonical rational coordinates using
/// `Real::exact_rational`; `None` declines a representation, not a geometry
/// or a mathematically rational value hidden in a symbolic expression.
fn orient_d_exact_rational_sign(points: &[Vec<Real>], dimension: usize) -> Option<Sign> {
    let anchor = points[0]
        .iter()
        .map(Real::exact_rational)
        .collect::<Option<Vec<_>>>()?;
    let mut matrix = Vec::with_capacity(dimension);
    for coordinate in 0..dimension {
        let mut row = Vec::with_capacity(dimension);
        for point in &points[1..] {
            row.push(point[coordinate].exact_rational()? - &anchor[coordinate]);
        }
        matrix.push(row);
    }
    Some(exact_rational_determinant_sign(matrix))
}

/// Eliminates the query row from a rational lifted determinant.
///
/// Assumes validated shape and declines any structurally nonrational coordinate.
/// Subtracting the final query row and expanding along the last column yields
/// rows `[point-query, |point|²-|query|²]`, with the full determinant's sign.
/// The last entry is a difference of norms, not a squared translated norm.
fn insphere_d_exact_rational_sign(
    simplex: &[Vec<Real>],
    query: &[Real],
    dimension: usize,
) -> Option<Sign> {
    let query = query
        .iter()
        .map(Real::exact_rational)
        .collect::<Option<Vec<_>>>()?;
    let query_norm = rational_squared_norm(&query);
    let mut matrix = Vec::with_capacity(dimension + 1);
    for point in simplex {
        let point = point
            .iter()
            .map(Real::exact_rational)
            .collect::<Option<Vec<_>>>()?;
        let mut row = Vec::with_capacity(dimension + 1);
        row.extend(
            point
                .iter()
                .zip(&query)
                .map(|(coordinate, query_coordinate)| coordinate - query_coordinate),
        );
        row.push(rational_squared_norm(&point) - &query_norm);
        matrix.push(row);
    }
    Some(exact_rational_determinant_sign(matrix))
}

/// Sums exact coordinate squares in order, using zero for an empty slice.
fn rational_squared_norm(point: &[Rational]) -> Rational {
    point.iter().fold(Rational::zero(), |sum, coordinate| {
        sum + coordinate * coordinate
    })
}

/// Returns a square rational matrix's determinant sign by Bareiss elimination.
///
/// Requires square input (debug-asserted). Each column uses its first nonzero
/// remaining entry as pivot, tracking row-swap parity. Missing pivots yield
/// zero; division uses the preceding nonzero pivot. The empty determinant is
/// one. Rational arithmetic does not require integer exact divisibility.
///
/// The schedule uses O(n³) rational arithmetic operations and O(n²) stored
/// entries. These are not bit-complexity or byte bounds: coefficient growth
/// and scalar arithmetic costs remain input-dependent.
fn exact_rational_determinant_sign(mut matrix: Vec<Vec<Rational>>) -> Sign {
    let size = matrix.len();
    debug_assert!(matrix.iter().all(|row| row.len() == size));
    if size == 0 {
        return Sign::Positive;
    }
    if size == 1 {
        return rational_sign(&matrix[0][0]);
    }

    let mut previous_pivot = Rational::one();
    let mut odd_swaps = false;
    for pivot_column in 0..size - 1 {
        let Some(pivot_row) =
            (pivot_column..size).find(|&row| !matrix[row][pivot_column].is_zero())
        else {
            return Sign::Zero;
        };
        if pivot_row != pivot_column {
            matrix.swap(pivot_row, pivot_column);
            odd_swaps = !odd_swaps;
        }

        let pivot = matrix[pivot_column][pivot_column].clone();
        let pivot_values = matrix[pivot_column].clone();
        for row in matrix.iter_mut().skip(pivot_column + 1) {
            let leading = row[pivot_column].clone();
            for column in pivot_column + 1..size {
                let numerator = &row[column] * &pivot - &leading * &pivot_values[column];
                row[column] = if pivot_column == 0 {
                    numerator
                } else {
                    numerator / &previous_pivot
                };
            }
            row[pivot_column] = Rational::zero();
        }
        previous_pivot = pivot;
    }

    let sign = rational_sign(&matrix[size - 1][size - 1]);
    if odd_swaps { sign.reversed() } else { sign }
}

/// Classifies an exact rational, testing positive before negative.
fn rational_sign(value: &Rational) -> Sign {
    if value.is_positive() {
        Sign::Positive
    } else if value.is_negative() {
        Sign::Negative
    } else {
        Sign::Zero
    }
}

/// Builds an exact edge-column determinant expression from validated points.
///
/// Construction alone does not decide its sign or attach certainty.
fn orient_d_determinant(points: &[Vec<Real>], dimension: usize) -> Real {
    let anchor = &points[0];
    let mut matrix = Vec::with_capacity(dimension);
    for row in 0..dimension {
        let mut values = Vec::with_capacity(dimension);
        for point in &points[1..] {
            values.push(&point[row] - &anchor[row]);
        }
        matrix.push(values);
    }
    determinant(&matrix)
}

/// Builds the full lifted determinant, with the query as the final row.
///
/// Assumes validated shape; retains coordinate, squared-norm and final-one
/// columns without a symbolic pivot or sign decision.
fn insphere_d_determinant(simplex: &[Vec<Real>], query: &[Real], dimension: usize) -> Real {
    let mut matrix = Vec::with_capacity(dimension + 2);
    for point in simplex
        .iter()
        .map(Vec::as_slice)
        .chain(std::iter::once(query))
    {
        let mut row = Vec::with_capacity(dimension + 2);
        row.extend(point.iter().cloned());
        row.push(squared_norm(point));
        row.push(Real::one());
        matrix.push(row);
    }
    determinant(&matrix)
}

/// Builds the ordered sum of exact coordinate squares, starting at zero.
fn squared_norm(point: &[Real]) -> Real {
    point.iter().fold(Real::zero(), |sum, coordinate| {
        sum + coordinate * coordinate
    })
}

/// Constructs a square matrix determinant without scalar division.
///
/// Use the subset table through order 16. Above that, try at most n²
/// cofactor descents, then restart from the original matrix with Berkowitz
/// if needed. These limits control the schedule, not total scalar costs,
/// coefficient growth or the size of retained expressions.
fn determinant(matrix: &[Vec<Real>]) -> Real {
    let n = matrix.len();
    if n <= 16 {
        return determinant_subset_dp(matrix);
    }
    expand_minors(matrix, &mut n.saturating_mul(n)).unwrap_or_else(|| determinant_berkowitz(matrix))
}

/// Compute the determinant of a square matrix by the Berkowitz recurrence.
///
/// For a trailing block `[[a, R], [C, M]]`, multiply the descending
/// coefficients of `det(xI - M)` by the series with coefficients
/// `1, -a, -RC, -RMC, ...`, truncating to the new degree. This follows
/// by expanding the block determinant at infinity. The final constant
/// coefficient is `(-1)^n det(A)`, including one for the empty matrix.
///
/// No division or pivot tests are needed. O(n⁴) scalar operations and
/// O(n) extra scalar slots exclude retained expression graphs and bit costs.
fn determinant_berkowitz(matrix: &[Vec<Real>]) -> Real {
    debug_assert!(matrix.iter().all(|row| row.len() == matrix.len()));
    let mut coefficients = vec![Real::one()];
    for i in (0..matrix.len()).rev() {
        let row = &matrix[i][i + 1..];
        let lower = &matrix[i + 1..];
        let mut series = Vec::with_capacity(row.len() + 2);
        series.extend([Real::one(), -&matrix[i][i]]);
        let mut column: Vec<_> = lower.iter().map(|r| r[i].clone()).collect();
        for power in 0..row.len() {
            let product = |v: &[Real]| v.iter().zip(&column).map(|(a, b)| a * b).sum::<Real>();
            series.push(-product(row));
            if power + 1 < row.len() {
                column = lower.iter().map(|r| product(&r[i + 1..])).collect();
            }
        }
        coefficients = (0..series.len())
            .map(|degree| {
                coefficients
                    .iter()
                    .zip(series[..=degree].iter().rev())
                    .map(|(a, b)| a * b)
                    .sum()
            })
            .collect();
    }
    let constant = coefficients.pop().expect("monic characteristic polynomial");
    if matrix.len().is_multiple_of(2) {
        constant
    } else {
        -constant
    }
}

/// Division-free subset dynamic programming for determinant expansion.
///
/// A state records the signed sum for assigning the first `popcount(mask)`
/// rows to the selected columns. This evaluates the same Leibniz polynomial as
/// recursive minors with 2^n table slots and O(n 2^n) scalar arithmetic steps,
/// without requiring a proof of a nonzero symbolic pivot. Those counts exclude
/// expression and scalar-operation costs. Requires a square matrix and a size
/// small enough for the bit mask and allocation; the dispatcher caps it at 16.
/// The empty determinant is one. Appending a column changes sign for each
/// previously selected column to its right, counting permutation inversions.
fn determinant_subset_dp(matrix: &[Vec<Real>]) -> Real {
    let size = matrix.len();
    debug_assert!(matrix.iter().all(|row| row.len() == size));
    if size == 0 {
        return Real::one();
    }
    let state_count = 1_usize << size;
    let mut sums = vec![None; state_count];
    sums[0] = Some(Real::one());

    for mask in 0..state_count - 1 {
        let partial = sums[mask]
            .take()
            .expect("every determinant subset state is reachable");
        let row = mask.count_ones() as usize;
        for (column, coefficient) in matrix[row].iter().enumerate() {
            let bit = 1_usize << column;
            if mask & bit != 0 {
                continue;
            }
            let mut term = &partial * coefficient;
            if (mask >> (column + 1)).count_ones() % 2 != 0 {
                term = -term;
            }
            let next = mask | bit;
            sums[next] = Some(match sums[next].take() {
                Some(sum) => sum + term,
                None => term,
            });
        }
    }

    sums[state_count - 1].take().unwrap_or_else(Real::zero)
}

/// Try first-row expansion of a square matrix without cloning submatrices.
/// The stack depth selects the next row. Active columns keep their original
/// order, so the removed slot gives the cofactor parity in the current minor.
/// Each frame saves that slot, its original column and the preceding sum.
///
/// Skip only structural zeros. Charge each descent against one shared
/// allowance. Refusal discards every partial sum. Each descent and return
/// costs at most linear index work. The explicit stack and column list
/// use O(n) slots, excluding expression storage. The empty determinant is one.
fn expand_minors(matrix: &[Vec<Real>], remaining: &mut usize) -> Option<Real> {
    if matrix.is_empty() {
        return Some(Real::one());
    }
    let mut columns: Vec<_> = (0..matrix.len()).collect();
    let mut pending = Vec::with_capacity(matrix.len());
    let mut next = 0;
    let mut total = Real::zero();
    loop {
        let row = &matrix[pending.len()];
        if columns.len() == 1 {
            total = row[columns[0]].clone();
        } else if let Some(slot) =
            (next..columns.len()).find(|&i| !row[columns[i]].definitely_zero())
        {
            *remaining = remaining.checked_sub(1)?;
            pending.push((slot, columns.remove(slot), total));
            total = Real::zero();
            next = 0;
            continue;
        }

        let Some((slot, column, mut sum)) = pending.pop() else {
            return Some(total);
        };
        let term = &matrix[pending.len()][column] * &total;
        if slot.is_multiple_of(2) {
            sum += term;
        } else {
            sum -= term;
        }
        columns.insert(slot, column);
        next = slot + 1;
        total = sum;
    }
}

/// Determinant-schedule comparisons, symbolic fallbacks and explicit failures.
#[cfg(test)]
mod tests {
    use super::*;

    /// Policy permitting the qualified terminal used by fallback fixtures.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Expands a square matrix along its first row, recursively cloning minors.
    ///
    /// Skips only structurally known zero coefficients, preserving symbolic
    /// possibilities. The empty determinant is one; dense expansion has factorial
    /// work and supplies no total-resource bound.
    fn determinant_recursive(matrix: &[Vec<Real>]) -> Real {
        match matrix.len() {
            0 => Real::one(),
            1 => matrix[0][0].clone(),
            size => {
                let mut total = Real::zero();
                for column in 0..size {
                    if matrix[0][column].definitely_zero() {
                        continue;
                    }
                    let minor = determinant_minor(matrix, 0, column);
                    let term = &matrix[0][column] * &determinant_recursive(&minor);
                    if column % 2 == 0 {
                        total += term;
                    } else {
                        total -= term;
                    }
                }
                total
            }
        }
    }

    /// Clones entries except the selected row and column for cofactor expansion.
    ///
    /// Internal callers supply valid indices in a square matrix; this helper
    /// filters rather than validating those preconditions.
    fn determinant_minor(
        matrix: &[Vec<Real>],
        remove_row: usize,
        remove_column: usize,
    ) -> Vec<Vec<Real>> {
        matrix
            .iter()
            .enumerate()
            .filter(|(row, _)| *row != remove_row)
            .map(|(_, row)| {
                row.iter()
                    .enumerate()
                    .filter(|(column, _)| *column != remove_column)
                    .map(|(_, value)| value.clone())
                    .collect()
            })
            .collect()
    }

    /// Advances a deterministic xorshift stream and emits an integer in -5..=5.
    fn next_coordinate(state: &mut u64) -> Real {
        *state ^= *state << 13;
        *state ^= *state >> 7;
        *state ^= *state << 17;
        Real::from(((*state >> 32) % 11) as i32 - 5)
    }

    /// Constructs the same edge matrix using recursive minors as a schedule oracle.
    fn recursive_orient_d_determinant(points: &[Vec<Real>], dimension: usize) -> Real {
        let anchor = &points[0];
        let matrix = (0..dimension)
            .map(|row| {
                points[1..]
                    .iter()
                    .map(|point| &point[row] - &anchor[row])
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();
        determinant_recursive(&matrix)
    }

    /// Constructs the full lifted matrix for comparison with reduced Bareiss.
    fn recursive_insphere_d_determinant(
        simplex: &[Vec<Real>],
        query: &[Real],
        dimension: usize,
    ) -> Real {
        let query_row = query.to_vec();
        let matrix = simplex
            .iter()
            .chain(std::iter::once(&query_row))
            .map(|point| {
                let mut row = Vec::with_capacity(dimension + 2);
                row.extend(point.iter().cloned());
                row.push(squared_norm(point));
                row.push(Real::one());
                row
            })
            .collect::<Vec<_>>();
        determinant_recursive(&matrix)
    }

    /// Compares rational orientation signs with recursive expansion in dimensions 1–5.
    #[test]
    fn exact_rational_orient_d_path_matches_recursive_determinant() {
        let mut state = 0x243f_6a88_85a3_08d3_u64;
        for dimension in 1..=5 {
            for _ in 0..200 {
                let points = (0..=dimension)
                    .map(|_| {
                        (0..dimension)
                            .map(|_| next_coordinate(&mut state))
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>();
                let expected = rational_sign(
                    &recursive_orient_d_determinant(&points, dimension)
                        .exact_rational()
                        .expect("integer determinant should stay rational"),
                );
                assert_eq!(
                    orient_d_exact_rational_sign(&points, dimension),
                    Some(expected),
                    "dimension={dimension}, points={points:?}",
                );
            }
        }
    }

    /// Compares reduced rational sphere signs with full lifted minors in dimensions 1–4.
    #[test]
    fn exact_rational_insphere_d_path_matches_recursive_determinant() {
        let mut state = 0x1319_8a2e_0370_7344_u64;
        for dimension in 1..=4 {
            for _ in 0..100 {
                let simplex = (0..=dimension)
                    .map(|_| {
                        (0..dimension)
                            .map(|_| next_coordinate(&mut state))
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>();
                let query = (0..dimension)
                    .map(|_| next_coordinate(&mut state))
                    .collect::<Vec<_>>();
                let expected = rational_sign(
                    &recursive_insphere_d_determinant(&simplex, &query, dimension)
                        .exact_rational()
                        .expect("integer determinant should stay rational"),
                );
                assert_eq!(
                    insphere_d_exact_rational_sign(&simplex, &query, dimension),
                    Some(expected),
                    "dimension={dimension}, simplex={simplex:?}, query={query:?}",
                );
            }
        }
    }

    /// Checks pi-coordinate rational declines and generic orientation/sphere values.
    ///
    /// Translation compares returned signs, not their certainty or dispatch counts.
    #[test]
    fn symbolic_nd_inputs_retain_generic_real_fallback() {
        let points = vec![
            vec![Real::zero(), Real::zero()],
            vec![Real::pi(), Real::zero()],
            vec![Real::zero(), Real::one()],
        ];
        assert_eq!(orient_d_exact_rational_sign(&points, 2), None);
        assert_eq!(
            crate::orient_d(&points, APPROX).unwrap().value(),
            Some(Sign::Positive)
        );

        let quarter = Real::from(Rational::fraction(1, 4).unwrap());
        let rational_simplex = vec![
            vec![Real::zero(), Real::zero()],
            vec![Real::one(), Real::zero()],
            vec![Real::zero(), Real::one()],
        ];
        let rational_query = vec![quarter.clone(), quarter.clone()];
        let expected = crate::insphere_d(&rational_simplex, &rational_query, APPROX)
            .unwrap()
            .value();

        let translated_simplex = vec![
            vec![Real::pi(), Real::zero()],
            vec![Real::pi() + Real::one(), Real::zero()],
            vec![Real::pi(), Real::one()],
        ];
        let translated_query = vec![Real::pi() + quarter.clone(), quarter];
        assert_eq!(
            insphere_d_exact_rational_sign(&translated_simplex, &translated_query, 2),
            None
        );
        assert_eq!(
            crate::insphere_d(&translated_simplex, &translated_query, APPROX)
                .unwrap()
                .value(),
            expected
        );

        assert_eq!(
            insphere_d_exact_rational_sign(&translated_simplex, &rational_query, 2),
            None
        );
    }

    /// Retains invalid shape, strict unresolved identity, empty determinant and
    /// sparse size-seventeen fallback witnesses alongside the proved identity.
    #[test]
    fn invalid_and_unresolved_nd_inputs_remain_explicit() {
        let invalid_simplex = vec![vec![Real::zero()], vec![Real::one()]];
        assert_eq!(
            insphere_d_with_policy(&invalid_simplex, &[], PredicatePolicy::STRICT),
            Err(SimplexError::QueryDimension {
                expected: 1,
                actual: 0
            })
        );

        let terminal_zero = {
            let sine = Real::e().sin();
            let cosine = Real::e().cos();
            let original = &sine * &sine + &cosine * &cosine - Real::one();
            // Preserve the original identity as a newly certified proof case.
            assert_eq!(
                original.exact_rational_normal_form(),
                Some(hyperreal::Rational::zero())
            );
            // A separate angle-addition identity retains the terminal-policy control.
            crate::test_support::terminally_unresolved_zero()
        };
        let unresolved = vec![vec![Real::zero()], vec![terminal_zero]];
        for policy in [PredicatePolicy::STRICT, APPROX, PredicatePolicy::STRICT] {
            let expected = if policy == PredicatePolicy::STRICT {
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
            } else {
                PredicateOutcome::decided(false, Certainty::Approximate, Escalation::Refined)
            };
            assert_eq!(
                affine_independent_d_with_policy(&unresolved, policy),
                Ok(expected)
            );
        }

        assert_eq!(exact_rational_determinant_sign(Vec::new()), Sign::Positive);

        let sparse_large = vec![vec![Real::zero(); 17]; 17];
        assert_eq!(
            determinant(&sparse_large).exact_rational(),
            Some(Rational::zero())
        );
    }

    /// One active column per row needs exactly n−1 descents even above
    /// order 64. A swap of distant columns must reverse the product.
    #[test]
    fn sparse_determinant_keeps_linear_descent_count() {
        let mut matrix = vec![vec![Real::zero(); 65]; 65];
        for (i, row) in matrix.iter_mut().enumerate() {
            row[i] = Real::from(2);
        }
        matrix[0][0] = Real::pi();
        let expected = Real::pi() * Real::from(2).powi_i64(64).unwrap();
        for value in [expected.clone(), -expected] {
            let mut remaining = 64;
            assert_eq!(expand_minors(&matrix, &mut remaining).unwrap(), value);
            assert_eq!(remaining, 0);
            assert_eq!(determinant(&matrix), value);
            matrix.swap(0, 64);
        }
    }

    /// A shared allowance must stop expansion even after one cofactor
    /// succeeded. The exact determinant of this singular matrix is zero.
    #[test]
    fn partial_minor_expansion_cannot_publish_a_determinant() {
        let matrix = vec![vec![Real::one(); 17]; 17];
        let mut remaining = 17 * 17;
        assert_eq!(expand_minors(&matrix, &mut remaining), None);
        assert_eq!(remaining, 0);
        assert_eq!(
            determinant(&matrix).exact_rational(),
            Some(Rational::zero())
        );
    }

    /// Compares iterative cofactor, subset and Berkowitz values with recursive expansion for integer matrices of sizes 0–7.
    ///
    /// This compares schedules sharing scalar arithmetic, not a universal proof.
    #[test]
    fn subset_determinant_matches_recursive_minors() {
        let mut state = 0xa409_3822_299f_31d0_u64;
        for size in 0..=7 {
            for _ in 0..100 {
                let matrix = (0..size)
                    .map(|_| {
                        (0..size)
                            .map(|_| next_coordinate(&mut state))
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>();
                let expected = determinant_recursive(&matrix);
                let mut remaining = usize::MAX;
                assert_eq!(
                    expand_minors(&matrix, &mut remaining).as_ref(),
                    Some(&expected),
                    "size={size}, matrix={matrix:?}"
                );
                assert_eq!(
                    determinant_berkowitz(&matrix),
                    expected,
                    "size={size}, matrix={matrix:?}"
                );
                assert_eq!(
                    determinant_subset_dp(&matrix),
                    expected,
                    "size={size}, matrix={matrix:?}",
                );
            }
        }
    }
}
