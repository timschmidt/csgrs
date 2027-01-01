//! Determinantal subresultants in an eliminated variable over a retained source fiber.

use super::*;

/// Failure to construct a subresultant over a retained algebraic fiber.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberSubresultantError {
    /// The selected base root did not replay its singleton evidence.
    InvalidEvidence,
    /// A coefficient list is empty or the fiber specializes to zero or a constant at the base.
    InvalidPolynomial,
    /// The order exceeds one of the supplied polynomial degrees.
    InvalidOrder,
    /// A coefficient, matrix, minor or result table exceeded its layout
    /// limit or a checked reservation failed. No coefficients were published.
    StorageUnavailable,
    /// An exact arithmetic decision could not be completed.
    Undecided,
    /// The enclosing work budget recorded a denial before or during field arithmetic.
    BudgetExhausted,
}

/// Constructs a subresultant in `z` modulo `P(alpha)` and `F(alpha,u)`.
///
/// Each input stores its `z` coefficients in ascending order as polynomials
/// in `(alpha,u)`. The caller must certify that its last coefficient is
/// nonzero at the selected source root before using the subresultant sequence
/// as a GCD certificate. The source fiber may contain other conjugates.
///
/// Ring arithmetic reduces every product by the retained equations. No global
/// source projection or interpolation is needed. Manifest rational units may
/// reduce determinants before expansion. No element depending on the source
/// fiber coordinate is inverted. One common nonzero scale clears base-field
/// denominators across all returned coefficients, preserving the polynomial's
/// roots and its specialized GCD meaning. All evidence is replayed strictly.
/// Matrix construction and determinant expansion poll cancellation
/// between rows. A row can include expensive field arithmetic. A denied
/// base refinement or cancellation returns
/// [`AlgebraicFiberSubresultantError::BudgetExhausted`] before exporting any
/// coefficients. An ordinary undecided pivot can still use a division-free
/// determinant. A refused table, including a pivot minor, returns
/// [`AlgebraicFiberSubresultantError::StorageUnavailable`] without
/// attempting an alternative determinant. Scalar and field arithmetic
/// can still allocate internally. Matrix dimensions and coefficient growth can dominate the
/// work even when the operation needs no base refinement.
///
/// Coefficients in the returned vector are in ascending powers of `z`.
/// At positive maximal order the result is the reduced lower-degree input
/// (the second input for a tie), up to the common denominator scale. At
/// order zero two nonzero constants give the empty determinant, one.
///
/// For example, the resultant of `z - u` and `z + u` is `2u`. Both signs
/// of the root of `u² = 2` remain available in the returned coefficient.
///
/// ```
/// use hyperreal::Real;
/// use hypersolve::{AlgebraicRootRepresentation, BivariatePolynomial, subresultant_in_algebraic_fiber};
///
/// let row = |coefficients: &[i32]| {
///     BivariatePolynomial::new(vec![coefficients.iter().copied().map(Real::from).collect()])
/// };
/// let base = AlgebraicRootRepresentation::from_exact_value(&Real::from(2)).unwrap();
/// let fiber = BivariatePolynomial::new(vec![
///     vec![Real::zero(), Real::zero(), Real::one()],
///     vec![-Real::one()],
/// ]);
/// let result = subresultant_in_algebraic_fiber(
///     &[row(&[0, -1]), row(&[1])],
///     &[row(&[0, 1]), row(&[1])],
///     0, &fiber, &base,
/// ).unwrap();
/// assert_eq!(result, vec![row(&[0, 2])]);
/// ```
pub fn subresultant_in_algebraic_fiber(
    first: &[BivariatePolynomial],
    second: &[BivariatePolynomial],
    order: usize,
    fiber_equation: &BivariatePolynomial,
    retained_root: &AlgebraicRootRepresentation,
) -> Result<Vec<BivariatePolynomial>, AlgebraicFiberSubresultantError> {
    use AlgebraicFiberSubresultantError as Error;
    if first.is_empty() || second.is_empty() {
        return Err(Error::InvalidPolynomial);
    }
    let first_degree = first.len() - 1;
    let second_degree = second.len() - 1;
    if order > first_degree.min(second_degree) {
        return Err(Error::InvalidOrder);
    }
    let field_error = |error| match error {
        LocalFieldError::InvalidEvidence => Error::InvalidEvidence,
        LocalFieldError::BudgetExhausted => Error::BudgetExhausted,
        LocalFieldError::StorageUnavailable => Error::StorageUnavailable,
        _ => Error::Undecided,
    };
    let mut field =
        LocalAlgebraicField::new(retained_root, PredicatePolicy::STRICT).map_err(field_error)?;
    let construct = |field: &mut LocalAlgebraicField| -> Result<_, LocalFieldError> {
        let fiber = local_fiber_polynomial(fiber_equation, CurveResultantParameter::First, field)?;
        if fiber.len() <= 1 {
            return Ok(None);
        }
        let mut reduce = |coefficients: &[BivariatePolynomial]| -> Result<_, LocalFieldError> {
            let mut reduced = reserved_row(coefficients.len())?;
            for coefficient in coefficients {
                check_work()?;
                let coefficient =
                    local_fiber_polynomial(coefficient, CurveResultantParameter::First, field)?;
                reduced.push(local_polynomial_remainder(coefficient, &fiber, field)?);
            }
            Ok(reduced)
        };
        let first = reduce(first)?;
        let second = reduce(second)?;
        let coefficients = if order > 0 && order == first_degree.min(second_degree) {
            if first_degree < second_degree {
                first
            } else {
                second
            }
        } else {
            let first_rows = second_degree - order;
            let second_rows = first_degree - order;
            let rows = first_rows
                .checked_add(second_rows)
                .ok_or(LocalFieldError::StorageUnavailable)?;
            let columns = rows
                .checked_add(order)
                .ok_or(LocalFieldError::StorageUnavailable)?;
            let size = rows
                .checked_mul(columns)
                .ok_or(LocalFieldError::StorageUnavailable)?;
            let mut matrix = reserved_row(size)?;
            for _ in 0..rows {
                check_work()?;
                for _ in 0..columns {
                    matrix.push(local_polynomial_zero()?);
                }
            }
            for row in 0..first_rows {
                check_work()?;
                for (power, coefficient) in first.iter().enumerate() {
                    matrix[row * columns + row + first_degree - power] =
                        copy_local_polynomial(coefficient)?;
                }
            }
            for row in 0..second_rows {
                check_work()?;
                for (power, coefficient) in second.iter().enumerate() {
                    matrix[(first_rows + row) * columns + row + second_degree - power] =
                        copy_local_polynomial(coefficient)?;
                }
            }
            let mut coefficients = reserved_row(order + 1)?;
            if order == 0 {
                // The only minor is the entire square Sylvester matrix.
                coefficients.push(polynomial_matrix::determinant(
                    &matrix,
                    rows,
                    Some(&fiber),
                    field,
                )?);
            } else {
                // Every minor uses the same left columns. Only the last
                // column depends on the requested coefficient of z.
                let mut minor = reserved_row(rows * rows)?;
                for row in 0..rows {
                    check_work()?;
                    for column in 0..rows - 1 {
                        minor.push(copy_local_polynomial(&matrix[row * columns + column])?);
                    }
                    minor.push(Vec::new());
                }
                for power in 0..=order {
                    check_work()?;
                    for row in 0..rows {
                        minor[(row + 1) * rows - 1] =
                            copy_local_polynomial(&matrix[(row + 1) * columns - 1 - power])?;
                    }
                    coefficients.push(polynomial_matrix::determinant(
                        &minor,
                        rows,
                        Some(&fiber),
                        field,
                    )?);
                }
            }
            coefficients
        };
        // Clear denominators together: scaling each z coefficient separately
        // would change the very polynomial whose roots the caller replays.
        let mut lengths = reserved_row(coefficients.len())?;
        let mut count = 0_usize;
        for row in &coefficients {
            lengths.push(row.len());
            count = count
                .checked_add(row.len())
                .ok_or(LocalFieldError::StorageUnavailable)?;
        }
        let mut flattened = reserved_row(count)?;
        flattened.extend(coefficients.into_iter().flatten());
        let mut cleared = local_polynomial_clear_denominators(flattened, field)?.into_iter();
        // Clearing trims trailing zeros. Restore their positions before rebuilding each row.
        let mut coefficients = reserved_row(lengths.len())?;
        for length in lengths {
            check_work()?;
            let mut row = reserved_row(length)?;
            for _ in 0..length {
                row.push(match cleared.next() {
                    Some(value) => value,
                    None => LocalFieldElement::constant(Real::zero())?,
                });
            }
            coefficients.push(
                local_fiber_to_bivariate(row, CurveResultantParameter::First)?
                    .ok_or(LocalFieldError::Undecided)?,
            );
        }
        Ok(Some(coefficients))
    };
    let result = construct(&mut field);
    if crate::work_budget::exhaustion().is_some() {
        return Err(Error::BudgetExhausted);
    }
    result.map_err(field_error)?.ok_or(Error::InvalidPolynomial)
}

/// Check signs, zero divisors and common scaling in the selected coefficient ring.
#[cfg(test)]
mod tests {
    use super::*;

    /// Build a bivariate polynomial with rows indexed by ascending base power.
    fn coefficient(rows: &[&[i32]]) -> BivariatePolynomial {
        BivariatePolynomial::new(
            rows.iter()
                .map(|row| row.iter().copied().map(Real::from).collect())
                .collect(),
        )
    }

    /// Select the positive root of the base equation x² = 2.
    fn retained_root() -> AlgebraicRootRepresentation {
        super::super::tests::represented_root(
            vec![Real::from(-2), Real::zero(), Real::one()],
            Real::one(),
            Real::from(2),
            PredicatePolicy::STRICT,
        )
    }

    /// Check that permuting either matrix axis contributes its permutation sign.
    #[test]
    fn fiber_determinants_preserve_all_row_and_column_permutation_signs() {
        let root = retained_root();
        let mut field = LocalAlgebraicField::new(&root, PredicatePolicy::STRICT).unwrap();
        let convert = |p: &BivariatePolynomial, field: &mut LocalAlgebraicField| {
            local_fiber_polynomial(p, CurveResultantParameter::First, field).unwrap()
        };
        let fiber = convert(&coefficient(&[&[0, 0, 1], &[-1]]), &mut field);
        // det [[u,2,0], [alpha,u,1], [1,0,u]] = u^3-2*alpha*u+2
        // and u^2=alpha reduces this to 2-alpha*u.
        let entries = [
            coefficient(&[&[0, 1]]),
            coefficient(&[&[2]]),
            coefficient(&[&[0]]),
            coefficient(&[&[0], &[1]]),
            coefficient(&[&[0, 1]]),
            coefficient(&[&[1]]),
            coefficient(&[&[1]]),
            coefficient(&[&[0]]),
            coefficient(&[&[0, 1]]),
        ]
        .map(|entry| convert(&entry, &mut field));
        let expected = convert(&coefficient(&[&[2], &[0, -1]]), &mut field);
        let permutations = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        let inversions = |p: [usize; 3]| {
            usize::from(p[0] > p[1]) + usize::from(p[0] > p[2]) + usize::from(p[1] > p[2])
        };
        for rows in permutations {
            for columns in permutations {
                let mut matrix = Vec::new();
                for row in rows {
                    for column in columns {
                        matrix.push(entries[row * 3 + column].clone());
                    }
                }
                let actual =
                    polynomial_matrix::determinant(&matrix, 3, Some(&fiber), &mut field).unwrap();
                let expected = if (inversions(rows) + inversions(columns)) % 2 == 0 {
                    expected.clone()
                } else {
                    polynomial_matrix::negated(&expected).unwrap()
                };
                let difference =
                    polynomial_matrix::combine(&actual, &expected, true, &mut field).unwrap();
                assert!(local_polynomial_is_zero(&difference, &mut field).unwrap());
            }
        }
    }

    /// Equivalent coefficients αu and (√2 + r)u over the positive root of
    /// α² = 2. The sine addition residual r vanishes, but equating the two
    /// representations requires more than a structural zero test.
    fn equivalent_fiber_coefficients() -> [BivariatePolynomial; 2] {
        let residual = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        [
            coefficient(&[&[0], &[0, 1]]),
            BivariatePolynomial::new(vec![vec![
                Real::zero(),
                Real::from(2).sqrt().unwrap() + residual,
            ]]),
        ]
    }

    /// The unit pivot compares two off-diagonal coefficients that never enter
    /// the determinant. An ordinary decline permits the division-free proof of
    /// one, while a denied source refinement must reach the caller.
    #[test]
    fn fiber_unit_pivot_preserves_a_denied_refinement() {
        use crate::work_budget::{WorkBudget, WorkKind, with_budget};
        let root = retained_root();
        let mut field = LocalAlgebraicField::new(&root, PredicatePolicy::STRICT).unwrap();
        let mut convert = |p: &BivariatePolynomial| {
            local_fiber_polynomial(p, CurveResultantParameter::First, &mut field).unwrap()
        };
        let fiber = convert(&coefficient(&[&[0, 0, 1], &[-1]]));
        let zero = convert(&coefficient(&[&[0]]));
        let one = convert(&coefficient(&[&[1]]));
        let [p, q] = equivalent_fiber_coefficients().map(|c| convert(&c));
        // [[1, 0, p], [1, 1, q], [0, 0, 1]] has determinant one for every p and q.
        let entries = [
            one.clone(),
            zero.clone(),
            p,
            one.clone(),
            one.clone(),
            q,
            zero.clone(),
            zero,
            one,
        ];
        let denied = with_budget(WorkBudget::ZERO, || {
            let actual = polynomial_matrix::determinant(&entries, 3, Some(&fiber), &mut field);
            assert_eq!(
                crate::work_budget::exhaustion().map(|e| e.kind()),
                Some(WorkKind::RootRefinement)
            );
            assert_eq!(actual.unwrap_err(), LocalFieldError::BudgetExhausted);
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let result = polynomial_matrix::determinant(&entries, 3, Some(&fiber), &mut field).unwrap();
        assert_eq!(
            local_fiber_to_bivariate(result, CurveResultantParameter::First).unwrap(),
            Some(coefficient(&[&[1]]))
        );
    }

    /// Two monic quadratics with zero constant term have a common root at z=0.
    /// A denied coefficient query in their Sylvester matrix still stops the
    /// subresultant operation before it exports any polynomial.
    #[test]
    fn fiber_subresultant_returns_a_denial_from_its_unit_pivot() {
        use crate::work_budget::{WorkBudget, WorkKind, with_budget};
        let base = retained_root();
        let unit = coefficient(&[&[1]]);
        let zero = coefficient(&[&[0]]);
        let [p, q] = equivalent_fiber_coefficients();
        let first = [zero.clone(), p, unit.clone()];
        let second = [zero.clone(), q, unit];
        let fiber = coefficient(&[&[0, 0, 1], &[-1]]);
        let resultant = || subresultant_in_algebraic_fiber(&first, &second, 0, &fiber, &base);
        let denied = with_budget(WorkBudget::ZERO, || {
            let result = resultant();
            assert_eq!(
                crate::work_budget::exhaustion().map(|e| e.kind()),
                Some(WorkKind::RootRefinement)
            );
            assert_eq!(
                result,
                Err(AlgebraicFiberSubresultantError::BudgetExhausted)
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(resultant(), Ok(vec![zero]));
    }

    /// Compute the determinant of uI on both sheets of u² = u.
    #[test]
    fn fiber_determinants_keep_zero_divisors_without_scalar_units() {
        let root = retained_root();
        let mut field = LocalAlgebraicField::new(&root, PredicatePolicy::STRICT).unwrap();
        let fiber = local_fiber_polynomial(
            &coefficient(&[&[0, -1, 1]]), // u*(u-1)=0
            CurveResultantParameter::First,
            &mut field,
        )
        .unwrap();
        let u = local_fiber_polynomial(
            &coefficient(&[&[0, 1]]),
            CurveResultantParameter::First,
            &mut field,
        )
        .unwrap();
        let mut diagonal = vec![local_polynomial_zero().unwrap(); 9];
        for index in [0, 4, 8] {
            diagonal[index] = u.clone();
        }
        let actual =
            polynomial_matrix::determinant(&diagonal, 3, Some(&fiber), &mut field).unwrap();
        // det(u I)=u^3=u on both components, including the zero sheet.
        let difference = polynomial_matrix::combine(&actual, &u, true, &mut field).unwrap();
        assert!(local_polynomial_is_zero(&difference, &mut field).unwrap());
    }

    /// Reduce a source power using its retained equation before eliminating the target.
    #[test]
    fn subresultants_reduce_source_conjugates_without_global_projection() {
        let root = retained_root();
        let fiber = coefficient(&[&[0, 0, 1], &[-1]]); // u²-alpha
        let first = [
            coefficient(&[&[0, -1]]),
            coefficient(&[&[0]]),
            coefficient(&[&[1]]),
        ];
        let second = [
            coefficient(&[&[0, 1]]),
            coefficient(&[&[0]]),
            coefficient(&[&[1]]),
        ];
        assert_eq!(
            subresultant_in_algebraic_fiber(&first, &second, 0, &fiber, &root).unwrap(),
            vec![coefficient(&[&[0], &[4]])]
        ); // Res(z²-u,z²+u)=4u²=4alpha
        assert_eq!(
            subresultant_in_algebraic_fiber(&first, &second, 1, &fiber, &root).unwrap(),
            vec![coefficient(&[&[0, 2]]), coefficient(&[&[0]])]
        );
        let linear = [coefficient(&[&[0, -1]]), coefficient(&[&[1]])];
        let square = [
            coefficient(&[&[0], &[-1]]),
            coefficient(&[&[0]]),
            coefficient(&[&[1]]),
        ];
        assert_eq!(
            subresultant_in_algebraic_fiber(&linear, &square, 0, &fiber, &root).unwrap(),
            vec![coefficient(&[&[0]])]
        ); // u²-alpha vanishes on both source sheets
        assert_eq!(
            subresultant_in_algebraic_fiber(&linear, &square, 1, &fiber, &root).unwrap(),
            linear
        );
    }

    /// Clearing denominators in z−u³ must leave the same nonzero leading
    /// coefficient on both sheets of αu²=1. A zero pair would vanish
    /// at the expected root without preserving the polynomial.
    #[test]
    fn subresultants_preserve_one_scale_across_all_target_coefficients() {
        let root = retained_root();
        let fiber = coefficient(&[&[-1], &[0, 0, 1]]); // alpha*u²-1
        let first = [
            coefficient(&[&[0, -1]]),
            coefficient(&[&[0]]),
            coefficient(&[&[1]]),
        ];
        let second = [coefficient(&[&[0, 0, 0, -1]]), coefficient(&[&[1]])];
        let result = subresultant_in_algebraic_fiber(&first, &second, 1, &fiber, &root).unwrap();
        let alpha = Real::from(2).sqrt().unwrap();
        let beta = (Real::one() / &alpha).unwrap().sqrt().unwrap();
        let evaluate = |p: &BivariatePolynomial, u: &Real| {
            p.coefficients.iter().rev().fold(Real::zero(), |sum, row| {
                sum * &alpha + Real::eval_poly(row, u)
            })
        };
        assert_eq!(result.len(), 2);
        let scale = evaluate(&result[1], &beta);
        assert!(
            matches!(
                compare_reals(&scale, &Real::zero(), PredicatePolicy::STRICT).value(),
                Some(Ordering::Less | Ordering::Greater)
            ),
            "denominator clearing must preserve a nonzero scale"
        );
        for u in [beta.clone(), -beta] {
            let constant = evaluate(&result[0], &u);
            let leading = evaluate(&result[1], &u);
            assert_eq!(
                compare_reals(&leading, &scale, PredicatePolicy::STRICT).value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(
                    &(constant + leading * &u * &u * &u),
                    &Real::zero(),
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
        assert_eq!(
            subresultant_in_algebraic_fiber(&first, &second, 2, &fiber, &root),
            Err(AlgebraicFiberSubresultantError::InvalidOrder)
        );
    }
}
