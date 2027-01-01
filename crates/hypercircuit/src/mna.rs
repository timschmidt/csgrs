//! Modified nodal analysis with one equation per non-ground voltage or introduced branch current.
//!
//! Stamping fixes row and column order. Replay uses the stored matrix and right-hand side.
//! After public edits it certifies only the current equations. It cannot establish that
//! they still represent the original circuit or its choice of ground.

use std::collections::{BTreeMap, BTreeSet};

use hyperreal::{Real, ZeroKnowledge};
use hypersolve::{DenseResidualReplayError, PredicatePolicy, replay_dense_linear_residuals};

use crate::{BranchId, CircuitError, CircuitResult, ComponentId, NetId, PartRef};

/// Identity of one MNA column. A net and a branch may share a name
/// because their voltage and current are distinct unknowns.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum MnaUnknown {
    /// Voltage of a non-ground net.
    NetVoltage(
        /// Non-ground net whose voltage is measured relative to ground.
        NetId,
    ),
    /// Current through an introduced branch, such as a voltage source.
    BranchCurrent(
        /// Introduced current variable paired with the branch voltage equation.
        BranchId,
    ),
}

/// One device contribution to the linear equations. Each absent terminal
/// denotes ground. Terminal voltage is the potential at `pos` minus the
/// potential at `neg`. Positive current flows from `pos` to `neg`.
/// Assembly adds the supplied coefficients without checking passivity or
/// physical units. Keep the stamps for source and part attribution. The
/// dense equations retain only column identities and scalar values.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum LinearStamp {
    /// Conductance between two nets. `None` means ground.
    Conductance {
        /// Source device for this admittance, including a linearized device.
        component: ComponentId,
        /// Optional part reference carried through hierarchy expansion.
        part: Option<PartRef>,
        /// First terminal in the voltage difference that drives current.
        pos: Option<NetId>,
        /// Return terminal subtracted in the driving voltage difference.
        neg: Option<NetId>,
        /// Multiplier of the terminal voltage difference in the current law.
        conductance: Real,
    },
    /// Current source from `pos` to `neg`.
    CurrentSource {
        /// Device contributing this independent current term.
        component: ComponentId,
        /// Node where the source current leaves, decreasing the right-hand side.
        pos: Option<NetId>,
        /// Node where the source current enters, increasing the right-hand side.
        neg: Option<NetId>,
        /// Signed current, which may include a linearization offset.
        current: Real,
    },
    /// Ideal voltage source introducing one branch-current unknown.
    VoltageSource {
        /// Source device, including an inductor represented by a DC short.
        component: ComponentId,
        /// Unique name of the current column and matching voltage equation.
        branch: BranchId,
        /// Node with coefficient +1 in the branch equation.
        pos: Option<NetId>,
        /// Node with coefficient −1 in the branch equation.
        neg: Option<NetId>,
        /// Prescribed voltage difference, zero for a short.
        voltage: Real,
    },
    /// Voltage-controlled current source from `pos` to `neg`.
    Vccs {
        /// Controlled device contributing to the output rows.
        component: ComponentId,
        /// Node from which the controlled current flows.
        pos: Option<NetId>,
        /// Node into which the controlled current flows.
        neg: Option<NetId>,
        /// Node whose voltage adds to the controlling difference.
        ctrl_pos: Option<NetId>,
        /// Node whose voltage is subtracted from the controlling difference.
        ctrl_neg: Option<NetId>,
        /// Signed output current per unit of control voltage.
        transconductance: Real,
    },
    /// Conductance in parallel with a history current for one transient step.
    Companion {
        /// Reactive device whose state supplied the history term.
        component: ComponentId,
        /// Node where the companion current leaves.
        pos: Option<NetId>,
        /// Node where the companion current returns.
        neg: Option<NetId>,
        /// Voltage coefficient computed by the time integration rule.
        conductance: Real,
        /// Additive current from the prior state, independent of the new voltage.
        history_current: Real,
    },
}

/// Dense equations `A*x = b` in the supplied voltage and branch order.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearMnaSystem {
    /// Distinct column identities in candidate order.
    pub unknowns: Vec<MnaUnknown>,
    /// One current balance per net and one voltage equation per branch.
    pub matrix: Vec<Vec<Real>>,
    /// Net current injections followed by the imposed branch voltages at assembly.
    pub rhs: Vec<Real>,
}

/// Exact residual replay report for a candidate vector.
#[derive(Clone, Debug, PartialEq)]
pub struct ResidualReplayReport {
    /// Signed imbalance `A*x - b` for every stored row, even on rejection.
    pub residuals: Vec<Real>,
    /// True when every residual was certified zero.
    pub accepted: bool,
}

/// Exact linear solve candidate together with mandatory residual certification.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearSolveReport {
    /// Candidate values in [`LinearMnaSystem::unknowns`] order.
    pub candidate: Vec<Real>,
    /// Exact replay of `A*x - b` for the returned candidate.
    pub replay: ResidualReplayReport,
}

impl LinearMnaSystem {
    /// Allocate a square dense system with the supplied nets first and voltage-source
    /// branches in stamp order. Ground terminals contribute no row or column.
    /// Only `None` denotes ground here. Use [`crate::Circuit::linear_mna_system`]
    /// to resolve a circuit’s named ground.
    /// Duplicate net or branch IDs and terminals missing from the supplied nets are errors.
    /// Assembly uses quadratic matrix storage and does not require a nonsingular system.
    pub fn from_stamps(nets: Vec<NetId>, stamps: &[LinearStamp]) -> CircuitResult<Self> {
        Self::assemble(nets, stamps, None)
    }

    /// Resolve an optional circuit reference in every terminal position.
    /// Its name must be disjoint from the voltage unknowns.
    pub(crate) fn assemble(
        nets: Vec<NetId>,
        stamps: &[LinearStamp],
        ground: Option<&NetId>,
    ) -> CircuitResult<Self> {
        let branch_count = stamps
            .iter()
            .filter(|stamp| matches!(stamp, LinearStamp::VoltageSource { .. }))
            .count();
        let mut unknowns = Vec::with_capacity(nets.len() + branch_count);
        unknowns.extend(nets.into_iter().map(MnaUnknown::NetVoltage));
        for stamp in stamps {
            if let LinearStamp::VoltageSource { branch, .. } = stamp {
                unknowns.push(MnaUnknown::BranchCurrent(branch.clone()));
            }
        }

        let mut net_indices = BTreeMap::new();
        let mut branch_indices = BTreeMap::new();
        for (slot, unknown) in unknowns.iter().enumerate() {
            match unknown {
                MnaUnknown::NetVoltage(net) => {
                    if Some(net) == ground || net_indices.insert(net, slot).is_some() {
                        return Err(CircuitError::DuplicateUnknown);
                    }
                }
                MnaUnknown::BranchCurrent(branch) => {
                    if branch_indices.insert(branch, slot).is_some() {
                        return Err(CircuitError::DuplicateUnknown);
                    }
                }
            }
        }

        let n = unknowns.len();
        let mut matrix = vec![vec![Real::zero(); n]; n];
        let mut rhs = vec![Real::zero(); n];

        for stamp in stamps {
            match stamp {
                LinearStamp::Conductance {
                    pos,
                    neg,
                    conductance,
                    ..
                } => {
                    let (pos, neg) = net_pair(&net_indices, ground, pos, neg)?;
                    stamp_conductance(&mut matrix, pos, neg, conductance);
                }
                LinearStamp::CurrentSource {
                    pos, neg, current, ..
                } => {
                    let (pos, neg) = net_pair(&net_indices, ground, pos, neg)?;
                    stamp_current(&mut rhs, pos, neg, current);
                }
                LinearStamp::VoltageSource {
                    branch,
                    pos,
                    neg,
                    voltage,
                    ..
                } => {
                    let (pos, neg) = net_pair(&net_indices, ground, pos, neg)?;
                    let branch = branch_indices
                        .get(branch)
                        .copied()
                        .ok_or(CircuitError::MissingNet)?;
                    stamp_voltage(&mut matrix, &mut rhs, branch, pos, neg, voltage);
                }
                LinearStamp::Vccs {
                    pos,
                    neg,
                    ctrl_pos,
                    ctrl_neg,
                    transconductance,
                    ..
                } => {
                    let (pos, neg) = net_pair(&net_indices, ground, pos, neg)?;
                    let (ctrl_pos, ctrl_neg) = net_pair(&net_indices, ground, ctrl_pos, ctrl_neg)?;
                    stamp_vccs(&mut matrix, pos, neg, ctrl_pos, ctrl_neg, transconductance);
                }
                LinearStamp::Companion {
                    pos,
                    neg,
                    conductance,
                    history_current,
                    ..
                } => {
                    let (pos, neg) = net_pair(&net_indices, ground, pos, neg)?;
                    stamp_conductance(&mut matrix, pos, neg, conductance);
                    stamp_current(&mut rhs, pos, neg, history_current);
                }
            }
        }

        Ok(Self {
            unknowns,
            matrix,
            rhs,
        })
    }

    /// Require one value and one complete equation per distinct unknown.
    /// Repeated net or branch IDs return [`CircuitError::DuplicateUnknown`]
    /// even if the candidate values agree. For a valid system, classify every
    /// entry of `A*x − b` under the strict predicate policy. A decided nonzero
    /// residual gives a rejected report. An undecided sign gives an error. A
    /// denied solver scope returns [`CircuitError::WorkDenied`] with its receipt.
    /// If either dense replay vector cannot be reserved, return
    /// [`CircuitError::ReplayStorageUnavailable`]. Identity validation and
    /// scalar operations may still allocate separately.
    pub fn replay_candidate(&self, candidate: &[Real]) -> CircuitResult<ResidualReplayReport> {
        if candidate.len() != self.unknowns.len() {
            return Err(CircuitError::CandidateLengthMismatch);
        }

        validate_mna_system(&self.unknowns, &self.matrix, &self.rhs)?;
        self.replay_validated(candidate)
    }

    /// Replay after checking the stored system and vector length. Elimination
    /// works on copies, so the same checks cover the resulting candidate.
    fn replay_validated(&self, candidate: &[Real]) -> CircuitResult<ResidualReplayReport> {
        let report = replay_dense_linear_residuals(
            &self.matrix,
            &self.rhs,
            candidate,
            -64,
            PredicatePolicy::STRICT,
        )
        .map_err(|error| match error {
            DenseResidualReplayError::StorageUnavailable => CircuitError::ReplayStorageUnavailable,
            DenseResidualReplayError::WorkDenied(error) => CircuitError::WorkDenied(error),
            DenseResidualReplayError::DimensionMismatch => CircuitError::CandidateLengthMismatch,
            DenseResidualReplayError::UnknownResidual => CircuitError::UnknownResidual,
        })?;

        Ok(ResidualReplayReport {
            residuals: report.residuals,
            accepted: report.accepted,
        })
    }

    /// Solves a square linear MNA system by exact-aware Gauss-Jordan elimination.
    ///
    /// Check dimensions and reject repeated column identities before
    /// copying the matrix. Each pivot must be certified nonzero. If no
    /// pivot is available, an unresolved zero test is distinct from proved
    /// singularity. Replay the result against the stored equations.
    /// Dense storage is quadratic and scalar operation count is cubic.
    /// Work checks between columns do not bound individual scalar operations.
    pub fn solve_exact(&self) -> CircuitResult<LinearSolveReport> {
        let dimension = self.unknowns.len();
        validate_mna_system(&self.unknowns, &self.matrix, &self.rhs)?;
        crate::predicate::check_solver_work()?;
        let mut matrix = self.matrix.clone();
        let mut rhs = self.rhs.clone();
        for column in 0..dimension {
            crate::predicate::check_solver_work()?;
            let mut pivot = None;
            let mut unknown_pivot = false;
            for (row, candidate) in matrix.iter().enumerate().skip(column) {
                match candidate[column].zero_status() {
                    ZeroKnowledge::NonZero => {
                        pivot = Some(row);
                        break;
                    }
                    ZeroKnowledge::Unknown => unknown_pivot = true,
                    ZeroKnowledge::Zero => {}
                }
            }
            crate::predicate::check_solver_work()?;
            let Some(pivot) = pivot else {
                return Err(if unknown_pivot {
                    CircuitError::IndeterminateLinearPivot
                } else {
                    CircuitError::SingularLinearSystem
                });
            };
            matrix.swap(column, pivot);
            rhs.swap(column, pivot);
            let divisor = matrix[column][column].clone();
            for entry in &mut matrix[column][column..] {
                *entry = (entry.clone() / divisor.clone()).map_err(CircuitError::LinearDivision)?;
            }
            rhs[column] = (rhs[column].clone() / divisor).map_err(CircuitError::LinearDivision)?;
            let pivot_row = matrix[column].clone();
            let pivot_rhs = rhs[column].clone();

            for row in 0..dimension {
                if row == column {
                    continue;
                }
                let factor = matrix[row][column].clone();
                if factor.zero_status() == ZeroKnowledge::Zero {
                    continue;
                }
                for (entry, pivot_entry) in
                    matrix[row][column..].iter_mut().zip(&pivot_row[column..])
                {
                    *entry = entry.clone() - factor.clone() * pivot_entry.clone();
                }
                rhs[row] = rhs[row].clone() - factor * pivot_rhs.clone();
            }
        }
        let replay = self.replay_validated(&rhs)?;
        if !replay.accepted {
            return Err(CircuitError::UnknownResidual);
        }
        Ok(LinearSolveReport {
            candidate: rhs,
            replay,
        })
    }
}

/// Check the current equations before solving or replaying a public MNA system.
/// Poll for a prior denial before examining identities. Strictly increasing
/// columns need only a scan. Other orders use up to one borrowed key per
/// column and O(n log n) comparisons without reordering the equations.
/// Interval snapshots check shape separately to report the duplicate slot.
pub(crate) fn validate_mna_system<T>(
    unknowns: &[MnaUnknown],
    matrix: &[Vec<T>],
    rhs: &[T],
) -> CircuitResult<()> {
    validate_mna_shape(unknowns.len(), matrix, rhs)?;
    crate::predicate::check_solver_work()?;
    if !unknowns.is_sorted_by(|a, b| a < b) {
        let mut seen = BTreeSet::new();
        for unknown in unknowns {
            if !seen.insert(unknown) {
                return Err(CircuitError::DuplicateUnknown);
            }
        }
    }
    Ok(())
}

/// Require exactly one complete equation for each ordered unknown before solving or replaying.
pub(crate) fn validate_mna_shape<T>(
    dimension: usize,
    matrix: &[Vec<T>],
    rhs: &[T],
) -> CircuitResult<()> {
    if matrix.len() != dimension
        || rhs.len() != dimension
        || matrix.iter().any(|row| row.len() != dimension)
    {
        return Err(CircuitError::CandidateLengthMismatch);
    }
    Ok(())
}

/// Map a grounded terminal to no index and a named terminal to its declared voltage column.
fn net_index(
    index: &BTreeMap<&NetId, usize>,
    ground: Option<&NetId>,
    net: &Option<NetId>,
) -> CircuitResult<Option<usize>> {
    net.as_ref()
        .filter(|name| Some(*name) != ground)
        .map(|net| index.get(net).copied().ok_or(CircuitError::MissingNet))
        .transpose()
}

/// Resolve positive then negative terminal, returning the first missing-net error.
pub(crate) fn net_pair(
    index: &BTreeMap<&NetId, usize>,
    ground: Option<&NetId>,
    pos: &Option<NetId>,
    neg: &Option<NetId>,
) -> CircuitResult<(Option<usize>, Option<usize>)> {
    Ok((
        net_index(index, ground, pos)?,
        net_index(index, ground, neg)?,
    ))
}

/// Add the two-terminal conductance to each non-ground diagonal and subtract it at mutual entries.
fn stamp_conductance(
    matrix: &mut [Vec<Real>],
    pos: Option<usize>,
    neg: Option<usize>,
    conductance: &Real,
) {
    if let Some(p) = pos {
        matrix[p][p] = matrix[p][p].clone() + conductance;
    }
    if let Some(n) = neg {
        matrix[n][n] = matrix[n][n].clone() + conductance;
    }
    if let (Some(p), Some(n)) = (pos, neg) {
        matrix[p][n] = matrix[p][n].clone() - conductance;
        matrix[n][p] = matrix[n][p].clone() - conductance;
    }
}

/// A current flowing from positive to negative leaves the first RHS and enters the second.
fn stamp_current(rhs: &mut [Real], pos: Option<usize>, neg: Option<usize>, current: &Real) {
    if let Some(p) = pos {
        rhs[p] = rhs[p].clone() - current;
    }
    if let Some(n) = neg {
        rhs[n] = rhs[n].clone() + current;
    }
}

/// Couple branch current to terminal KCL and impose the signed terminal voltage in the branch row.
fn stamp_voltage(
    matrix: &mut [Vec<Real>],
    rhs: &mut [Real],
    branch: usize,
    pos: Option<usize>,
    neg: Option<usize>,
    voltage: &Real,
) {
    if let Some(p) = pos {
        matrix[p][branch] = matrix[p][branch].clone() + Real::one();
        matrix[branch][p] = matrix[branch][p].clone() + Real::one();
    }
    if let Some(n) = neg {
        matrix[n][branch] = matrix[n][branch].clone() - Real::one();
        matrix[branch][n] = matrix[branch][n].clone() - Real::one();
    }
    rhs[branch] = rhs[branch].clone() + voltage;
}

/// Add gain times the control voltage difference to the positive output row and subtract it at the negative row.
fn stamp_vccs(
    matrix: &mut [Vec<Real>],
    pos: Option<usize>,
    neg: Option<usize>,
    ctrl_pos: Option<usize>,
    ctrl_neg: Option<usize>,
    transconductance: &Real,
) {
    if let (Some(row), Some(col)) = (pos, ctrl_pos) {
        matrix[row][col] = matrix[row][col].clone() + transconductance;
    }
    if let (Some(row), Some(col)) = (pos, ctrl_neg) {
        matrix[row][col] = matrix[row][col].clone() - transconductance;
    }
    if let (Some(row), Some(col)) = (neg, ctrl_pos) {
        matrix[row][col] = matrix[row][col].clone() - transconductance;
    }
    if let (Some(row), Some(col)) = (neg, ctrl_neg) {
        matrix[row][col] = matrix[row][col].clone() + transconductance;
    }
}
