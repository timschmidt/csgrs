//! Diagnose consistency and homogeneous nullity of active affine equality and soft rows.
//!
//! Stored rational systems with multiple rows share a rectangular elimination.
//! Other systems use descending minors. An unresolved minor can block a rank
//! proof only after every other minor of that order has been tried.

use std::collections::TryReserveError;

use hyperreal::{CertifiedRealSign, Real, RealSign};

use crate::affine::AffineResidual;
use crate::analysis::ProblemAnalysis;
use crate::bareiss::{BareissError, bareiss_update, determinant_bareiss};
use crate::integer_interpolation::{collect_row, reserved_row, sturm_primitive_row};
use crate::model::ConstraintKind;
use crate::work_budget::check_work;

/// Conclusion for the equality system, independent of candidate values and variable bounds.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExactAffineRankStatus {
    /// Both ranks are certified and equal. The affine equations are consistent.
    Certified,
    /// The augmented rank is larger by one. No joint solution exists.
    Inconsistent,
    /// At least one active equality or soft row lacked a retained affine form.
    UnsupportedNonAffineRows,
    /// No nonzero minor was certified at this order. The first unresolved
    /// determinant sign prevents descent to a smaller order. The row and
    /// column lists have equal length and describe that determinant in full.
    UndecidedMinor {
        /// Constraint indices in the source problem, omitting skipped rows.
        constraint_indices: Vec<usize>,
        /// Variable positions in the source problem. Position `variable_count`
        /// denotes the constant column of the augmented system.
        columns: Vec<usize>,
        /// Requested binary refinement floor for the determinant sign.
        min_precision: i32,
    },
    /// Workspace reservation, elimination, determinant construction or the active work scope stopped the search.
    Stopped(
        /// Original kernel error, including the receipt on work denial.
        BareissError,
    ),
}

/// Rank evidence for active equality-like rows. Inspect the status before
/// using nullity as the dimension of an affine solution set.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactAffineRankReport {
    /// Consistency decision or the obstruction to completing it.
    pub status: ExactAffineRankStatus,
    /// Number of source variables, including fixed ones.
    pub variable_count: usize,
    /// Number of active equality or soft rows with a retained affine form.
    pub equality_row_count: usize,
    /// Active inequalities skipped by this equality-rank diagnostic.
    pub skipped_non_equality_rows: usize,
    /// Source constraint indices of active equality or soft rows without affine forms.
    /// Empty if the index list itself could not be reserved. Check the status first.
    pub unsupported_rows: Vec<usize>,
    /// Certified coefficient rank, retained if only the augmented sign search is open.
    pub coefficient_rank: Option<usize>,
    /// Certified rank of `[A | c]` when both ranks are available.
    pub augmented_rank: Option<usize>,
    /// Dimension of the kernel of A whenever its rank is known. The affine
    /// solution set may still be empty or its consistency undecided.
    pub degrees_of_freedom: Option<usize>,
}

/// Compare the ranks of A and `[A | c]` for residuals `Ax + c`.
///
/// Treat active soft rows as equations and skip active inequalities. Include
/// fixed variables as columns. A missing affine form withholds both ranks.
/// Empty systems have rank zero. A nonzero constant can prove inconsistency
/// even when there are no variable columns.
///
/// For multiple stored rational rows, one rectangular Bareiss pass uses
/// at most `O(m n²)` scalar updates for m rows and n variable columns.
/// Otherwise visit coefficient minors, then augmented minors, in descending
/// order with column selections varying first. Only the current minor and
/// its indices, the first unresolved selection and determinant scratch
/// are needed in addition to row references. This can take combinatorial
/// work. A nonzero minor supersedes open signs at its order. A determinant
/// error stops immediately.
///
/// The binary refinement floor applies only to sign queries. An unresolved
/// augmented sign preserves the coefficient rank and homogeneous nullity.
/// Work denial (even on an empty system) and refused workspace withhold
/// both ranks. A failed reservation for row indices, a matrix, normalization
/// or minor evidence reports [`BareissError::StorageUnavailable`]. Scalar
/// payloads may still allocate separately. Work polls before and after the
/// search and between elimination rows or minors do not bound coefficient
/// growth, scalar work or allocation.
pub fn analyze_exact_affine_rank(
    analysis: &ProblemAnalysis<'_>,
    min_precision: i32,
) -> ExactAffineRankReport {
    use ExactAffineRankStatus as Status;
    let n = analysis.problem().variables.len();
    let equalities = analysis
        .problem()
        .constraints
        .iter()
        .enumerate()
        .filter(|(_, c)| {
            c.active && matches!(c.kind, ConstraintKind::Equality | ConstraintKind::Soft)
        })
        .map(|(i, _)| (i, analysis.affine_residuals()[i].as_ref()));

    // Count first so a stopped report still describes the entire input.
    // Only one of the two source tables will be needed.
    let mut equality_row_count = 0;
    let mut unsupported_count = 0;
    for (_, row) in equalities.clone() {
        if row.is_some() {
            equality_row_count += 1;
        } else {
            unsupported_count += 1;
        }
    }
    let skipped_non_equality_rows =
        analysis.facts().active_constraint_count - equality_row_count - unsupported_count;
    let mut report = ExactAffineRankReport {
        status: Status::UnsupportedNonAffineRows,
        variable_count: n,
        equality_row_count,
        skipped_non_equality_rows,
        unsupported_rows: Vec::new(),
        coefficient_rank: None,
        augmented_rank: None,
        degrees_of_freedom: None,
    };
    if unsupported_count > 0 {
        match report.unsupported_rows.try_reserve_exact(unsupported_count) {
            Ok(()) => report.unsupported_rows.extend(
                equalities
                    .clone()
                    .filter_map(|(i, row)| row.is_none().then_some(i)),
            ),
            Err(error) => report.status = Status::Stopped(error.into()),
        }
    }
    if let Err(receipt) = check_work() {
        report.status = Status::Stopped(BareissError::WorkDenied(receipt));
        return report;
    }
    if unsupported_count > 0 {
        return report;
    }

    let mut rows = match reserved_row(equality_row_count) {
        Ok(rows) => rows,
        Err(error) => {
            report.status = Status::Stopped(error.into());
            return report;
        }
    };
    rows.extend(equalities.filter_map(|(i, row)| row.map(|row| (i, row))));
    let result = if rows.len() > 1 && rows.iter().all(|(_, row)| row.is_exact_rational()) {
        rational_ranks(&rows, n).map_err(Status::Stopped)
    } else {
        exact_matrix_rank(&rows, n, min_precision).and_then(|rank| {
            report.coefficient_rank = Some(rank);
            exact_matrix_rank(&rows, n + 1, min_precision).map(|augmented| (rank, augmented))
        })
    };
    if let Err(receipt) = check_work() {
        report.status = Status::Stopped(BareissError::WorkDenied(receipt));
        report.coefficient_rank = None;
        return report;
    }
    report.status = match result {
        Ok((rank, augmented)) => {
            report.coefficient_rank = Some(rank);
            report.augmented_rank = Some(augmented);
            if augmented > rank {
                Status::Inconsistent
            } else {
                Status::Certified
            }
        }
        Err(status @ Status::Stopped(BareissError::StorageUnavailable)) => {
            report.coefficient_rank = None;
            status
        }
        Err(status) => status,
    };
    report.degrees_of_freedom = report.coefficient_rank.map(|rank| n - rank);
    report
}

/// Clear fractional row denominators by positive scaling, then pivot only
/// in the coefficient columns. At each pivot the active suffix undergoes
/// invertible row operations. A skipped column vanishes below the pivot
/// prefix. After the last column, a nonzero remaining constant increases
/// the rank by one. Earlier columns are never read again. The previous
/// pivot divides each cross difference by the Bareiss minor identity
/// applied to the chosen pivot columns, even after skips and row swaps.
/// The caller verifies that each row including its constant has stored
/// rational entries. Positive row scaling and the exact integer updates
/// preserve that representation.
fn rational_ranks(
    rows: &[(usize, &AffineResidual)],
    n: usize,
) -> Result<(usize, usize), BareissError> {
    let mut work = reserved_row(rows.len())?;
    for &(_, row) in rows {
        check_work().map_err(BareissError::WorkDenied)?;
        let mut values = reserved_row(n + 1)?;
        values.extend_from_slice(row.coefficients());
        values.push(row.constant().clone());
        if row.coefficient_exact().exact_integer_count != values.len() {
            values = sturm_primitive_row(&values)?.expect("all entries are stored rationals");
        }
        work.push(values);
    }

    let nonzero = |v: &Real| {
        !v.exact_rational_ref()
            .expect("integer Bareiss entry")
            .is_zero()
    };
    let mut rank = 0;
    let mut previous = Real::one();
    for column in 0..n {
        check_work().map_err(BareissError::WorkDenied)?;
        let Some(pivot) = (rank..work.len()).find(|&i| nonzero(&work[i][column])) else {
            continue;
        };
        work.swap(rank, pivot);
        let (basis, rest) = work.split_at_mut(rank + 1);
        let pivot_row = &basis[rank];
        let pivot = &pivot_row[column];
        for row in rest {
            check_work().map_err(BareissError::WorkDenied)?;
            // Scaling is still required for a zero eliminand unless it is the identity.
            if !nonzero(&row[column]) && pivot == &previous {
                continue;
            }
            for j in column + 1..=n {
                row[j] = bareiss_update(pivot, &row[j], &row[column], &pivot_row[j], &previous)
                    .ok_or(BareissError::UnsupportedDivision { pivot: column })?;
            }
        }
        rank += 1;
        if rank == rows.len() {
            return Ok((rank, rank));
        }
        previous = pivot.clone();
    }
    let inconsistent = work[rank..].iter().any(|row| nonzero(&row[n]));
    Ok((rank, rank + usize::from(inconsistent)))
}

/// Search square minors of the indicated column prefix in descending order.
/// One nonzero minor settles an order. Moving down requires proof that
/// every minor at the current order vanishes.
fn exact_matrix_rank(
    matrix: &[(usize, &AffineResidual)],
    column_count: usize,
    min_precision: i32,
) -> Result<usize, ExactAffineRankStatus> {
    let storage = |error: TryReserveError| ExactAffineRankStatus::Stopped(error.into());
    let row_count = matrix.len();
    for size in (1..=row_count.min(column_count)).rev() {
        let mut unresolved_minor = None;
        let mut rows = collect_row(0..size).map_err(storage)?;
        let mut columns = collect_row(0..size).map_err(storage)?;
        loop {
            let minor = minor_matrix(matrix, &rows, &columns).map_err(storage)?;
            let determinant = determinant_bareiss(&minor, min_precision)
                .map_err(ExactAffineRankStatus::Stopped)?;
            match determinant.determinant.certified_sign_until(min_precision) {
                CertifiedRealSign::Known {
                    sign: RealSign::Negative | RealSign::Positive,
                    ..
                } => return Ok(size),
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                } => {}
                CertifiedRealSign::Unknown { min_precision } => {
                    if unresolved_minor.is_none() {
                        unresolved_minor = Some(ExactAffineRankStatus::UndecidedMinor {
                            constraint_indices: collect_row(rows.iter().map(|&i| matrix[i].0))
                                .map_err(storage)?,
                            columns: crate::root_isolation::copy_row(&columns).map_err(storage)?,
                            min_precision,
                        });
                    }
                }
            }
            if !advance_minor(&mut rows, &mut columns, row_count, column_count) {
                break;
            }
        }
        if let Some(status) = unresolved_minor {
            return Err(status);
        }
    }
    Ok(0)
}

/// Copy one selected square, interpreting the column after the coefficient
/// vector as the original residual constant.
fn minor_matrix(
    matrix: &[(usize, &AffineResidual)],
    rows: &[usize],
    columns: &[usize],
) -> Result<Vec<Vec<Real>>, TryReserveError> {
    let mut minor = reserved_row(rows.len())?;
    for &row in rows {
        let affine = matrix[row].1;
        minor.push(collect_row(columns.iter().map(|&column| {
            if column == affine.coefficients().len() {
                affine.constant().clone()
            } else {
                affine.coefficients()[column].clone()
            }
        }))?);
    }
    Ok(minor)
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
