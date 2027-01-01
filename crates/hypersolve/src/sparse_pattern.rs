//! Symbolic fill and pivot scheduling for a square sparse matrix.
//!
//! Classify each accumulated input coefficient, then eliminate on occupied
//! positions. A scheduled fill can cancel during numeric elimination. A
//! schedule with pivots in every column still requires a numeric solve.

use std::collections::{BTreeMap, BTreeSet};

use hyperreal::{Real, RealSign};

use crate::integer_interpolation::{collect_row, reserved_row};
use crate::residual_replay::SparseResidualTerm;

/// Failure mode for exact sparse pattern analysis.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SparsePatternError {
    /// The declared matrix was not square.
    DimensionMismatch,
    /// The source-row permutation or the per-column step table could not be reserved.
    StorageUnavailable,
    /// A sparse term addressed a row or column outside the declared shape.
    TermOutOfBounds {
        /// Offending term row.
        row: usize,
        /// Offending term column.
        column: usize,
    },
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
/// Even a matrix with no terms needs one row index and one step per
/// column. Failure to reserve either table, including an unrepresentable
/// size, returns [`SparsePatternError::StorageUnavailable`] after shape
/// and term validation. An empty 0-by-0 matrix needs neither allocation.
/// Entry maps, fill sets, per-step lists and scalar payloads still use
/// ordinary allocation. The refinement floor is not a total work limit.
pub fn analyze_sparse_bareiss_elimination_pattern(
    row_count: usize,
    column_count: usize,
    terms: &[SparseResidualTerm],
    min_precision: i32,
) -> Result<SymbolicSparseFactorizationReport, SparsePatternError> {
    if row_count != column_count {
        return Err(SparsePatternError::DimensionMismatch);
    }

    let mut accumulated = BTreeMap::<(usize, usize), Real>::new();
    for term in terms {
        if term.row >= row_count || term.column >= column_count {
            return Err(SparsePatternError::TermOutOfBounds {
                row: term.row,
                column: term.column,
            });
        }
        accumulated
            .entry((term.row, term.column))
            .and_modify(|value| *value = value.clone() + term.coefficient.clone())
            .or_insert_with(|| term.coefficient.clone());
    }

    let mut entries = Vec::with_capacity(accumulated.len());
    let mut certified_nonzero_positions = Vec::new();
    let mut unknown_positions = Vec::new();
    let mut active = BTreeSet::<(usize, usize)>::new();
    let mut entry_status = BTreeMap::<(usize, usize), SparsePatternEntryStatus>::new();
    for ((row, column), value) in accumulated {
        let status = classify_entry(&value, min_precision);
        if status == SparsePatternEntryStatus::CertifiedNonzero {
            certified_nonzero_positions.push((row, column));
            active.insert((row, column));
        } else if status == SparsePatternEntryStatus::UnknownSign {
            unknown_positions.push((row, column));
            active.insert((row, column));
        }
        entry_status.insert((row, column), status.clone());
        entries.push(SparsePatternEntry {
            row,
            column,
            value,
            status,
        });
    }

    let mut steps =
        reserved_row(column_count).map_err(|_| SparsePatternError::StorageUnavailable)?;
    let mut source_rows =
        collect_row(0..row_count).map_err(|_| SparsePatternError::StorageUnavailable)?;
    let mut fill_in_positions = BTreeSet::<(usize, usize)>::new();
    let mut structurally_singular = false;

    for pivot in 0..row_count {
        let selected_row = (pivot..row_count).find(|row| active.contains(&(*row, pivot)));
        let Some(selected_row) = selected_row else {
            structurally_singular = true;
            steps.push(SymbolicSparseEliminationStep {
                pivot,
                selected_row: None,
                row_swap: None,
                pivot_status: None,
                eliminated_rows: Vec::new(),
                fill_in: Vec::new(),
                active_nonzeros_after_step: active.len(),
            });
            continue;
        };

        let row_swap = if selected_row == pivot {
            None
        } else {
            swap_active_rows(&mut active, pivot, selected_row);
            source_rows.swap(pivot, selected_row);
            Some((pivot, selected_row))
        };
        let pivot_status = entry_status.get(&(source_rows[pivot], pivot)).cloned();

        let pivot_trailing = active
            .iter()
            .filter_map(|(row, column)| (*row == pivot && *column > pivot).then_some(*column))
            .collect::<BTreeSet<_>>();
        let eliminated_rows = ((pivot + 1)..row_count)
            .filter(|row| active.contains(&(*row, pivot)))
            .collect::<Vec<_>>();
        let mut step_fill = BTreeSet::<(usize, usize)>::new();
        for row in &eliminated_rows {
            active.remove(&(*row, pivot));
            for column in &pivot_trailing {
                if !active.contains(&(*row, *column)) {
                    active.insert((*row, *column));
                    step_fill.insert((*row, *column));
                    fill_in_positions.insert((*row, *column));
                }
            }
        }

        steps.push(SymbolicSparseEliminationStep {
            pivot,
            selected_row: Some(selected_row),
            row_swap,
            pivot_status,
            eliminated_rows,
            fill_in: step_fill.into_iter().collect(),
            active_nonzeros_after_step: active.len(),
        });
    }

    Ok(SymbolicSparseFactorizationReport {
        row_count,
        column_count,
        entries,
        certified_nonzero_positions,
        unknown_positions,
        steps,
        fill_in_positions: fill_in_positions.into_iter().collect(),
        final_pattern: active.into_iter().collect(),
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

/// Exchange only the occupied coordinates of two working rows in the ordered pattern.
fn swap_active_rows(active: &mut BTreeSet<(usize, usize)>, left: usize, right: usize) {
    let left_positions = active
        .range((left, 0)..=(left, usize::MAX))
        .copied()
        .collect::<Vec<_>>();
    let right_positions = active
        .range((right, 0)..=(right, usize::MAX))
        .copied()
        .collect::<Vec<_>>();
    for position in left_positions.iter().chain(&right_positions) {
        active.remove(position);
    }
    for (_, column) in left_positions {
        active.insert((right, column));
    }
    for (_, column) in right_positions {
        active.insert((left, column));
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
