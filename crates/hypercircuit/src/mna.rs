//! Modified nodal analysis with one equation per non-ground voltage or introduced branch current.
//!
//! Stamping fixes row and column order. Replay uses the stored matrix and right-hand side.
//! It checks Kirchhoff and source equations in that representation, including after public edits.

use std::collections::BTreeMap;

use hyperreal::{Real, ZeroKnowledge};
use hypersolve::{DenseResidualReplayError, PredicatePolicy, replay_dense_linear_residuals};

use crate::{BranchId, CircuitError, CircuitResult, ComponentId, NetId, PartRef};

/// Unknown in a linear MNA system.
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

/// Linear circuit stamp.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub enum LinearStamp {
    /// Conductance between two nets. `None` means ground.
    Conductance {
        /// Component id.
        component: ComponentId,
        /// Optional part reference.
        part: Option<PartRef>,
        /// Positive terminal.
        pos: Option<NetId>,
        /// Negative terminal.
        neg: Option<NetId>,
        /// Exact conductance.
        conductance: Real,
    },
    /// Current source from `pos` to `neg`.
    CurrentSource {
        /// Component id.
        component: ComponentId,
        /// Positive terminal.
        pos: Option<NetId>,
        /// Negative terminal.
        neg: Option<NetId>,
        /// Exact source current.
        current: Real,
    },
    /// Ideal voltage source introducing one branch-current unknown.
    VoltageSource {
        /// Component id.
        component: ComponentId,
        /// Branch id.
        branch: BranchId,
        /// Positive terminal.
        pos: Option<NetId>,
        /// Negative terminal.
        neg: Option<NetId>,
        /// Exact source voltage.
        voltage: Real,
    },
    /// Voltage-controlled current source from `pos` to `neg`.
    Vccs {
        /// Component id.
        component: ComponentId,
        /// Positive output terminal.
        pos: Option<NetId>,
        /// Negative output terminal.
        neg: Option<NetId>,
        /// Positive control terminal.
        ctrl_pos: Option<NetId>,
        /// Negative control terminal.
        ctrl_neg: Option<NetId>,
        /// Exact transconductance gain.
        transconductance: Real,
    },
    /// Linear companion conductance plus history current for transient R/C/L setup.
    Companion {
        /// Component id.
        component: ComponentId,
        /// Positive terminal.
        pos: Option<NetId>,
        /// Negative terminal.
        neg: Option<NetId>,
        /// Exact companion conductance.
        conductance: Real,
        /// Exact history/source current from `pos` to `neg`.
        history_current: Real,
    },
}

/// Dense exact linear MNA system.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearMnaSystem {
    /// Unknown ordering.
    pub unknowns: Vec<MnaUnknown>,
    /// Dense matrix `A`.
    pub matrix: Vec<Vec<Real>>,
    /// Right-hand side `b`.
    pub rhs: Vec<Real>,
}

/// Exact residual replay report for a candidate vector.
#[derive(Clone, Debug, PartialEq)]
pub struct ResidualReplayReport {
    /// Residual vector `A*x - b`.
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

    /// Check one value and one complete equation per unknown, then classify every
    /// entry of `A*x − b` under the strict predicate policy. A decided nonzero
    /// residual gives a rejected report. An undecided sign gives an error. A
    /// denied solver scope returns [`CircuitError::WorkDenied`] with its receipt.
    pub fn replay_candidate(&self, candidate: &[Real]) -> CircuitResult<ResidualReplayReport> {
        if candidate.len() != self.unknowns.len() || self.matrix.len() != self.unknowns.len() {
            return Err(CircuitError::CandidateLengthMismatch);
        }

        let report = replay_dense_linear_residuals(
            &self.matrix,
            &self.rhs,
            candidate,
            -64,
            PredicatePolicy::STRICT,
        )
        .map_err(|error| match error {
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
    /// A pivot must be certified nonzero; an unknown zero predicate is reported
    /// rather than resolved by a floating tolerance. The result is replayed
    /// through the original equations before it is returned.
    pub fn solve_exact(&self) -> CircuitResult<LinearSolveReport> {
        let dimension = self.unknowns.len();
        validate_mna_shape(dimension, &self.matrix, &self.rhs)?;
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
                *entry = (entry.clone() / divisor.clone())
                    .map_err(|_| CircuitError::LinearSolveArithmetic)?;
            }
            rhs[column] =
                (rhs[column].clone() / divisor).map_err(|_| CircuitError::LinearSolveArithmetic)?;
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
        let replay = self.replay_candidate(&rhs)?;
        if !replay.accepted {
            return Err(CircuitError::UnknownResidual);
        }
        Ok(LinearSolveReport {
            candidate: rhs,
            replay,
        })
    }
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
fn net_pair(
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
