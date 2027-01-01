//! Symbolic fill and pivot scheduling for a square sparse matrix.
//!
//! Classify each accumulated input coefficient, then eliminate on occupied
//! positions. A scheduled fill can cancel during numeric elimination. A
//! schedule with pivots in every column still requires a numeric solve.

use crate::sparse_rows::{accumulate, merge_columns, push};
use std::collections::{HashMap, TryReserveError};

use hyperreal::{Real, RealSign};

use crate::integer_interpolation::{collect_row, reserved_row};
use crate::residual_replay::SparseResidualTerm;

/// Failure mode for exact sparse pattern analysis.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SparsePatternError {
    /// The declared matrix was not square.
    DimensionMismatch,
    /// A work limit or cancellation stopped the symbolic schedule.
    WorkDenied(
        /// First receipt retained by the active solver scope.
        crate::work_budget::BudgetExceeded,
    ),
    /// An assembly, active row, fill or report table could not be reserved.
    StorageUnavailable,
    /// A sparse term addressed a row or column outside the declared shape.
    TermOutOfBounds {
        /// Offending term row.
        row: usize,
        /// Offending term column.
        column: usize,
    },
}

impl From<TryReserveError> for SparsePatternError {
    /// A refused table cannot certify missing entries or a singular pattern.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Exact sign classification for an accumulated sparse entry.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SparsePatternEntryStatus {
    /// The accumulated entry is certified zero and omitted from the active
    /// structural pattern.
    CertifiedZero,
    /// The accumulated entry is certified nonzero and retained in the active
    /// structural pattern.
    CertifiedNonzero,
    /// The accumulated entry sign did not certify, so the pattern audit keeps
    /// it conservatively active.
    UnknownSign,
}

/// Exact accumulated sparse entry classified for pattern scheduling.
#[derive(Clone, Debug, PartialEq)]
pub struct SparsePatternEntry {
    /// Entry row.
    pub row: usize,
    /// Entry column.
    pub column: usize,
    /// Exact accumulated value for this coordinate.
    pub value: Real,
    /// Certified structural status for the entry.
    pub status: SparsePatternEntryStatus,
}

/// One symbolic elimination step in sparse Bareiss/Gaussian scheduling.
#[derive(Clone, Debug, PartialEq)]
pub struct SymbolicSparseEliminationStep {
    /// Pivot column.
    pub pivot: usize,
    /// Working row selected before this step’s swap, if the active column has a candidate.
    pub selected_row: Option<usize>,
    /// Whether a structural row swap was needed.
    pub row_swap: Option<(usize, usize)>,
    /// Status of the original entry in the selected source row and pivot column.
    /// An unsupplied coordinate reached by fill has no status. A supplied zero
    /// retains its source status even when fill makes its position active.
    pub pivot_status: Option<SparsePatternEntryStatus>,
    /// Rows whose pivot-column entry caused a symbolic elimination update.
    pub eliminated_rows: Vec<usize>,
    /// New symbolic fill entries introduced by this step.
    pub fill_in: Vec<(usize, usize)>,
    /// Occupied positions after this step, including retained upper rows and possible fill.
    pub active_nonzeros_after_step: usize,
}

/// Symbolic sparse factorization audit report.
#[derive(Clone, Debug, PartialEq)]
pub struct SymbolicSparseFactorizationReport {
    /// Declared row count.
    pub row_count: usize,
    /// Declared column count.
    pub column_count: usize,
    /// Exact accumulated entries, including certified zeros.
    pub entries: Vec<SparsePatternEntry>,
    /// Certified-nonzero structural positions before elimination.
    pub certified_nonzero_positions: Vec<(usize, usize)>,
    /// Unknown-sign positions retained conservatively in the structural
    /// pattern.
    pub unknown_positions: Vec<(usize, usize)>,
    /// Symbolic elimination steps.
    pub steps: Vec<SymbolicSparseEliminationStep>,
    /// Unique working coordinates at the time of insertion across all steps.
    /// A later swap can move a filled entry in the final pattern.
    pub fill_in_positions: Vec<(usize, usize)>,
    /// Final active structural pattern after symbolic elimination.
    pub final_pattern: Vec<(usize, usize)>,
    /// True when a pivot column had no active structural pivot candidate.
    pub structurally_singular: bool,
}

impl SymbolicSparseFactorizationReport {
    /// Returns true when every accumulated active entry had a certified sign
    /// and the symbolic schedule found a pivot in every column.
    pub fn fully_certified_pattern(&self) -> bool {
        self.unknown_positions.is_empty() && !self.structurally_singular
    }
}

/// Analyze an exact sparse matrix's symbolic Bareiss elimination pattern.
///
/// Terms encode `A[row, column] += coefficient`, with duplicate terms
/// accumulated exactly before structural classification. Certified zero
/// entries are removed from the active pattern; values that exhaust the
/// caller's scalar-refinement bound receive one strict exact-predicate pass,
/// while signs still unknown afterward remain conservatively active. The
/// fill simulation uses the standard sparse-elimination pattern rule: when a
/// row is eliminated by a pivot row, the row's trailing structure is unioned
/// with the pivot row's trailing structure. This uses sparse triangular
/// factorization scheduling. [`crate::solve_sparse_linear_system_bareiss_pattern_preserving`]
/// performs the numeric updates and strictly checks the actual pivots.
///
/// Shape and coordinate errors take precedence over reservations. Even an
/// unstamped matrix needs one source index and step per column unless its
/// order is zero. Refused tables or work denial discard the partial schedule.
/// Occupied rows and the report grow with the input and symbolic fill.
/// Polls between stamps, classifications and elimination steps do not bound
/// scalar payloads, a single row merge or total work.
pub fn analyze_sparse_bareiss_elimination_pattern(
    row_count: usize,
    column_count: usize,
    terms: &[SparseResidualTerm],
    min_precision: i32,
) -> Result<SymbolicSparseFactorizationReport, SparsePatternError> {
    if row_count != column_count {
        return Err(SparsePatternError::DimensionMismatch);
    }

    if let Some(term) = terms
        .iter()
        .find(|t| t.row >= row_count || t.column >= column_count)
    {
        return Err(SparsePatternError::TermOutOfBounds {
            row: term.row,
            column: term.column,
        });
    }

    let poll = || crate::work_budget::check_work().map_err(SparsePatternError::WorkDenied);
    poll()?;
    let mut source_rows = collect_row(0..row_count)?;
    let mut accumulated = reserved_row(row_count)?;
    accumulated.resize_with(row_count, Vec::new);
    let mut slots = HashMap::new();
    for term in terms {
        poll()?;
        let stamps = &mut accumulated[term.row];
        // A singleton row needs only one scalar slot during classification.
        if stamps.is_empty() {
            stamps.try_reserve_exact(1)?;
        }
        accumulate(stamps, &mut slots, term, Real::clone)?;
    }
    drop(slots);

    let mut entries = reserved_row(accumulated.iter().map(Vec::len).sum())?;
    let mut certified_nonzero_positions = Vec::new();
    let mut unknown_positions = Vec::new();
    let mut active = reserved_row(row_count)?;
    for (row, mut stamps) in accumulated.into_iter().enumerate() {
        poll()?;
        stamps.sort_unstable_by_key(|&(column, _)| column);
        let mut columns = reserved_row(stamps.len())?;
        for (column, value) in stamps {
            let status = classify_entry(&value, min_precision);
            poll()?;
            match status {
                SparsePatternEntryStatus::CertifiedZero => {}
                SparsePatternEntryStatus::CertifiedNonzero => {
                    push(&mut certified_nonzero_positions, (row, column))?;
                    columns.push(column);
                }
                SparsePatternEntryStatus::UnknownSign => {
                    push(&mut unknown_positions, (row, column))?;
                    columns.push(column);
                }
            }
            entries.push(SparsePatternEntry {
                row,
                column,
                value,
                status,
            });
        }
        active.push(columns);
    }

    // The stamp rows have been released before reserving the full schedule.
    let mut steps = reserved_row(column_count)?;
    let mut occupied = certified_nonzero_positions.len() + unknown_positions.len();
    let mut fill_in_positions = Vec::new();
    let mut structurally_singular = false;
    let mut scratch = Vec::new();
    for pivot in 0..row_count {
        poll()?;
        // Earlier columns have already been cleared in the remaining rows.
        // A skipped column had no occupied position in those rows.
        let selected_row = (pivot..row_count).find(|&row| active[row].first() == Some(&pivot));
        let mut eliminated_rows = Vec::new();
        let mut fill_in = Vec::new();
        let mut row_swap = None;
        let mut pivot_status = None;
        if let Some(selected) = selected_row {
            if selected != pivot {
                active.swap(pivot, selected);
                source_rows.swap(pivot, selected);
                row_swap = Some((pivot, selected));
            }
            pivot_status = entries
                .binary_search_by_key(&(source_rows[pivot], pivot), |entry| {
                    (entry.row, entry.column)
                })
                .ok()
                .map(|index| entries[index].status.clone());

            let (upper, remaining) = active.split_at_mut(pivot + 1);
            let trailing = &upper[pivot][1..];
            for (offset, columns) in remaining.iter_mut().enumerate() {
                if columns.first() != Some(&pivot) {
                    continue;
                }
                poll()?;
                let row = pivot + 1 + offset;
                push(&mut eliminated_rows, row)?;
                occupied -= 1;
                scratch.clear();
                for (column, existing, _) in merge_columns(
                    columns[1..].iter().map(|&c| (c, ())),
                    trailing.iter().map(|&c| (c, ())),
                ) {
                    if existing.is_none() {
                        push(&mut fill_in, (row, column))?;
                        push(&mut fill_in_positions, (row, column))?;
                        occupied += 1;
                    }
                    push(&mut scratch, column)?;
                }
                std::mem::swap(columns, &mut scratch);
            }
        } else {
            structurally_singular = true;
        }
        steps.push(SymbolicSparseEliminationStep {
            pivot,
            selected_row,
            row_swap,
            pivot_status,
            eliminated_rows,
            fill_in,
            active_nonzeros_after_step: occupied,
        });
    }
    fill_in_positions.sort_unstable();
    fill_in_positions.dedup();
    let mut final_pattern = reserved_row(occupied)?;
    for (row, columns) in active.into_iter().enumerate() {
        poll()?;
        final_pattern.extend(columns.into_iter().map(|column| (row, column)));
    }
    poll()?;
    Ok(SymbolicSparseFactorizationReport {
        row_count,
        column_count,
        entries,
        certified_nonzero_positions,
        unknown_positions,
        steps,
        fill_in_positions,
        final_pattern,
        structurally_singular,
    })
}

/// Retain unresolved source coefficients conservatively after the strict sign cascade.
fn classify_entry(value: &Real, min_precision: i32) -> SparsePatternEntryStatus {
    match crate::policy_division::strict_sign_after_refinement(value, min_precision) {
        Some(RealSign::Zero) => SparsePatternEntryStatus::CertifiedZero,
        Some(RealSign::Negative | RealSign::Positive) => SparsePatternEntryStatus::CertifiedNonzero,
        None => SparsePatternEntryStatus::UnknownSign,
    }
}

#[cfg(test)]
/// Check structural pivoting, duplicate cancellation, fill and unresolved input signs.
mod tests {
    use proptest::prelude::*;

    use super::*;

    /// Lift a fixture coefficient into exact scalar arithmetic.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Duplicate terms at (2, 0) cancel before elimination introduces fill at (1, 2).
    #[test]
    fn sparse_pattern_audit_reports_fill_and_zero_cancellation() {
        let report = analyze_sparse_bareiss_elimination_pattern(
            3,
            3,
            &[
                SparseResidualTerm {
                    row: 0,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 0,
                    column: 2,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 1,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 1,
                    column: 1,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 2,
                    column: 0,
                    coefficient: real(1),
                },
                SparseResidualTerm {
                    row: 2,
                    column: 0,
                    coefficient: real(-1),
                },
                SparseResidualTerm {
                    row: 2,
                    column: 2,
                    coefficient: real(1),
                },
            ],
            -64,
        )
        .unwrap();

        assert!(report.fully_certified_pattern());
        assert!(report.fill_in_positions.contains(&(1, 2)));
        assert!(report.entries.iter().any(|entry| entry.row == 2
            && entry.column == 0
            && entry.status == SparsePatternEntryStatus::CertifiedZero));
    }

    /// Malformed dimensions and out-of-range terms produce distinct shape diagnostics.
    #[test]
    fn sparse_pattern_audit_rejects_bad_shapes_and_bounds() {
        assert_eq!(
            analyze_sparse_bareiss_elimination_pattern(2, 3, &[], -64).unwrap_err(),
            SparsePatternError::DimensionMismatch
        );
        assert_eq!(
            analyze_sparse_bareiss_elimination_pattern(
                1,
                1,
                &[SparseResidualTerm {
                    row: 1,
                    column: 0,
                    coefficient: real(1),
                }],
                -64,
            )
            .unwrap_err(),
            SparsePatternError::TermOutOfBounds { row: 1, column: 0 }
        );
    }

    /// A dimension without any terms can still overflow the schedule.
    /// Reject shape and coordinate errors first. Order zero needs no pivots.
    #[test]
    fn sparse_pattern_checks_dimension_storage_after_validation() {
        let order = usize::MAX;
        let analyze = |rows, terms: &[SparseResidualTerm]| {
            analyze_sparse_bareiss_elimination_pattern(rows, order, terms, -64)
        };
        assert_eq!(analyze(0, &[]), Err(SparsePatternError::DimensionMismatch));
        let outside = SparseResidualTerm {
            row: 0,
            column: order,
            coefficient: real(1),
        };
        assert_eq!(
            analyze(order, &[outside]),
            Err(SparsePatternError::TermOutOfBounds {
                row: 0,
                column: order
            })
        );
        assert_eq!(
            analyze(order, &[]),
            Err(SparsePatternError::StorageUnavailable)
        );
        let empty = analyze_sparse_bareiss_elimination_pattern(0, 0, &[], -64).unwrap();
        assert!(empty.steps.is_empty());
        assert!(empty.fully_certified_pattern());
    }

    /// A strict predicate certifies the normal-derived input while the opaque zero stays active and unresolved.
    #[test]
    fn sparse_pattern_uses_strict_exact_fallback_without_guessing() {
        let positive = crate::test_support::exact_normal_positive();
        let report = analyze_sparse_bareiss_elimination_pattern(
            1,
            1,
            &[SparseResidualTerm {
                row: 0,
                column: 0,
                coefficient: positive,
            }],
            -64,
        )
        .unwrap();
        assert!(report.fully_certified_pattern());
        assert_eq!(
            report.entries[0].status,
            SparsePatternEntryStatus::CertifiedNonzero
        );

        let unsupported_zero = crate::test_support::terminal_zero();
        let report = analyze_sparse_bareiss_elimination_pattern(
            1,
            1,
            &[SparseResidualTerm {
                row: 0,
                column: 0,
                coefficient: unsupported_zero,
            }],
            -64,
        )
        .unwrap();
        assert!(!report.fully_certified_pattern());
        assert_eq!(
            report.entries[0].status,
            SparsePatternEntryStatus::UnknownSign
        );
    }

    /// A cyclic permutation uses seven swaps and ends with the original eight entries on the diagonal.
    #[test]
    fn sparse_pattern_row_swaps_touch_only_active_cyclic_entries() {
        let order = 8_usize;
        let terms = (0..order)
            .map(|row| SparseResidualTerm {
                row,
                column: (row + 1) % order,
                coefficient: real(1),
            })
            .collect::<Vec<_>>();

        let report = analyze_sparse_bareiss_elimination_pattern(order, order, &terms, -64).unwrap();

        assert!(report.fully_certified_pattern());
        assert!(report.fill_in_positions.is_empty());
        assert_eq!(
            report
                .steps
                .iter()
                .filter(|step| step.row_swap.is_some())
                .count(),
            order - 1
        );
        assert_eq!(
            report.final_pattern,
            (0..order).map(|index| (index, index)).collect::<Vec<_>>()
        );
    }

    proptest! {
        /// Positive diagonal matrices require no fill and retain exactly their supplied positions.
        #[test]
        fn generated_diagonal_patterns_have_no_fill(values in proptest::collection::vec(1_i16..=16, 1..8)) {
            let terms = values
                .iter()
                .enumerate()
                .map(|(index, value)| SparseResidualTerm {
                    row: index,
                    column: index,
                    coefficient: real(i64::from(*value)),
                })
                .collect::<Vec<_>>();

            let report = analyze_sparse_bareiss_elimination_pattern(
                values.len(),
                values.len(),
                &terms,
                -64,
            ).unwrap();

            prop_assert!(report.fully_certified_pattern());
            prop_assert!(report.fill_in_positions.is_empty());
            prop_assert_eq!(report.certified_nonzero_positions.len(), values.len());
        }
    }
}
