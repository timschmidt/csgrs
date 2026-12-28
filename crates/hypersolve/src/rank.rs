//! Certify the rank and nullity of the active affine equality and soft rows.
//! Compare the coefficient and augmented ranks to detect inconsistent equations.
//! Rank is the largest order with a provably nonzero minor once all larger
//! minors have been proved zero. Each pair of index selections uses linear
//! storage in the minor order. The number of determinants can still be
//! combinatorial. The precision floor governs sign refinement alone.

use hyperreal::{CertifiedRealSign, Real, RealSign};

use crate::analysis::ProblemAnalysis;
use crate::bareiss::{BareissError, determinant_bareiss};
use crate::model::ConstraintKind;

/// Status for exact affine rank diagnostics.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExactAffineRankStatus {
    /// Coefficient and augmented ranks were certified.
    Certified,
    /// The augmented rank is larger than the coefficient rank.
    Inconsistent,
    /// At least one active equality-like row was not affine.
    UnsupportedNonAffineRows,
    /// A determinant sign or exact Bareiss step could not be decided.
    Undecided,
}

/// Exact affine rank/DOF report for active equality-like rows.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactAffineRankReport {
    /// Final diagnostic status.
    pub status: ExactAffineRankStatus,
    /// Number of source variables.
    pub variable_count: usize,
    /// Number of active equality or soft rows with a retained affine form.
    pub equality_row_count: usize,
    /// Active non-equality rows skipped by this equality-rank diagnostic.
    pub skipped_non_equality_rows: usize,
    /// Source constraint indices of active equality or soft rows without affine forms.
    pub unsupported_rows: Vec<usize>,
    /// Certified rank of the coefficient matrix, when available.
    pub coefficient_rank: Option<usize>,
    /// Certified rank of the augmented matrix `[A | c]`, when available.
    pub augmented_rank: Option<usize>,
    /// Nullity of the coefficient matrix. On an inconsistent system this is the
    /// homogeneous nullity even though the affine solution set is empty.
    pub degrees_of_freedom: Option<usize>,
    /// Bareiss diagnostic that blocked the rank search. An unresolved minor sign
    /// records its order minus one in `UndecidedPivot::pivot`.
    pub error: Option<BareissError>,
}

/// Compute the coefficient and augmented ranks of the analyzed affine equations.
///
/// Active equality and soft rows are treated as equality-like equations.
/// Active inequalities are skipped because their rank contribution depends on
/// active-set certification. All variable columns participate, including fixed
/// ones. A missing affine form withholds both ranks. Search each matrix in
/// descending minor order, trying row selections first and varying columns
/// within each selection. Only the current minor and its two index lists are
/// needed for enumeration. The source matrices and determinant workspace
/// still require separate storage. A determinant error stops the search.
/// An unknown sign allows further minors of the same order to settle rank.
pub fn analyze_exact_affine_rank(
    analysis: &ProblemAnalysis<'_>,
    min_precision: i32,
) -> ExactAffineRankReport {
    let mut coefficients = Vec::new();
    let mut augmented = Vec::new();
    let mut unsupported_rows = Vec::new();
    let mut skipped_non_equality_rows = 0_usize;

    for (row_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if !constraint.active {
            continue;
        }
        if !matches!(
            constraint.kind,
            ConstraintKind::Equality | ConstraintKind::Soft
        ) {
            skipped_non_equality_rows += 1;
            continue;
        }
        let Some(affine) = &analysis.affine_residuals()[row_index] else {
            unsupported_rows.push(row_index);
            continue;
        };
        let row = affine.coefficients().to_vec();
        let mut augmented_row = row.clone();
        augmented_row.push(affine.constant().clone());
        coefficients.push(row);
        augmented.push(augmented_row);
    }

    if !unsupported_rows.is_empty() {
        return ExactAffineRankReport {
            status: ExactAffineRankStatus::UnsupportedNonAffineRows,
            variable_count: analysis.problem().variables.len(),
            equality_row_count: coefficients.len(),
            skipped_non_equality_rows,
            unsupported_rows,
            coefficient_rank: None,
            augmented_rank: None,
            degrees_of_freedom: None,
            error: None,
        };
    }

    let coefficient_rank = match exact_matrix_rank(&coefficients, min_precision) {
        Ok(rank) => rank,
        Err(error) => {
            return undecided_report(
                analysis,
                coefficients.len(),
                skipped_non_equality_rows,
                error,
            );
        }
    };
    let augmented_rank = match exact_matrix_rank(&augmented, min_precision) {
        Ok(rank) => rank,
        Err(error) => {
            return undecided_report(
                analysis,
                coefficients.len(),
                skipped_non_equality_rows,
                error,
            );
        }
    };
    let degrees_of_freedom = analysis
        .problem()
        .variables
        .len()
        .saturating_sub(coefficient_rank);
    ExactAffineRankReport {
        status: if augmented_rank > coefficient_rank {
            ExactAffineRankStatus::Inconsistent
        } else {
            ExactAffineRankStatus::Certified
        },
        variable_count: analysis.problem().variables.len(),
        equality_row_count: coefficients.len(),
        skipped_non_equality_rows,
        unsupported_rows,
        coefficient_rank: Some(coefficient_rank),
        augmented_rank: Some(augmented_rank),
        degrees_of_freedom: Some(degrees_of_freedom),
        error: None,
    }
}

/// Keep row counts and the blocking determinant error while withholding both ranks.
fn undecided_report(
    analysis: &ProblemAnalysis<'_>,
    equality_row_count: usize,
    skipped_non_equality_rows: usize,
    error: BareissError,
) -> ExactAffineRankReport {
    ExactAffineRankReport {
        status: ExactAffineRankStatus::Undecided,
        variable_count: analysis.problem().variables.len(),
        equality_row_count,
        skipped_non_equality_rows,
        unsupported_rows: Vec::new(),
        coefficient_rank: None,
        augmented_rank: None,
        degrees_of_freedom: None,
        error: Some(error),
    }
}

/// Search square minors in descending order. One nonzero minor settles an order.
/// Moving down requires proof that every minor at the current order vanishes.
fn exact_matrix_rank(matrix: &[Vec<Real>], min_precision: i32) -> Result<usize, BareissError> {
    let row_count = matrix.len();
    let column_count = matrix.first().map(Vec::len).unwrap_or(0);
    let max_rank = row_count.min(column_count);
    if max_rank == 0 {
        return Ok(0);
    }

    for size in (1..=max_rank).rev() {
        let mut unresolved_minor = false;
        let mut rows: Vec<_> = (0..size).collect();
        let mut columns: Vec<_> = (0..size).collect();
        loop {
            let minor = minor_matrix(matrix, &rows, &columns);
            let determinant = determinant_bareiss(&minor, min_precision)?;
            match determinant.determinant.certified_sign_until(min_precision) {
                CertifiedRealSign::Known {
                    sign: RealSign::Negative | RealSign::Positive,
                    ..
                } => return Ok(size),
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                } => {}
                CertifiedRealSign::Unknown { .. } => unresolved_minor = true,
            }
            if !advance_minor(&mut rows, &mut columns, row_count, column_count) {
                break;
            }
        }
        if unresolved_minor {
            return Err(BareissError::UndecidedPivot { pivot: size - 1 });
        }
    }
    Ok(0)
}

/// Copy the selected rows and columns in their original order for the determinant kernel.
fn minor_matrix(matrix: &[Vec<Real>], rows: &[usize], columns: &[usize]) -> Vec<Vec<Real>> {
    rows.iter()
        .map(|row| {
            columns
                .iter()
                .map(|column| matrix[*row][*column].clone())
                .collect()
        })
        .collect()
}

/// Advance one pair of increasing selections in row-major lexicographic
/// order. Carry from the last column choice to the next row choice. When
/// both lists wrap to their initial values every minor has been visited.
fn advance_minor(
    rows: &mut [usize],
    columns: &mut [usize],
    row_count: usize,
    column_count: usize,
) -> bool {
    for (indices, width) in [(columns, column_count), (rows, row_count)] {
        let size = indices.len();
        for i in (0..size).rev() {
            if indices[i] < width - (size - i) {
                let next = indices[i] + 1;
                for (offset, index) in indices[i..].iter_mut().enumerate() {
                    *index = next + offset;
                }
                return true;
            }
            indices[i] = i;
        }
    }
    false
}

/// Cross the row boundary twice and require every ordered 2-by-2 minor
/// of a 3-by-4 matrix exactly once, including the final lower-right minor.
#[test]
fn affine_rank_minor_order_matches_nested_selections() {
    let mut rows = [0, 1];
    let mut columns = [0, 1];
    for row in [[0, 1], [0, 2], [1, 2]] {
        for column in [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]] {
            assert_eq!((rows, columns), (row, column));
            let more = advance_minor(&mut rows, &mut columns, 3, 4);
            assert_eq!(more, (row, column) != ([1, 2], [2, 3]));
        }
    }
    assert_eq!((rows, columns), ([0, 1], [0, 1]));
}
