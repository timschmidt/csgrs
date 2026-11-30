//! Exact active-region enumeration for two-terminal, piecewise-affine circuit laws.
//! Each segment combination stamps one MNA system. Interval membership and comparisons
//! between complete solutions use Hypercircuit's strict predicate policy.

use crate::predicate::RealPredicateExt as _;
use crate::{
    CircuitError, ComponentId, LinearMnaSystem, LinearSolveReport, LinearStamp, MnaUnknown, NetId,
    Real,
};
use std::cmp::Ordering;
use std::fmt::{Display, Formatter};

/// Affine current law on the closed voltage interval from `lower` to `upper`.
/// Point intervals and overlapping segments are allowed.
#[derive(Clone, Debug, PartialEq)]
pub struct PiecewiseLinearSegment {
    /// Lower domain bound.
    pub lower: Real,
    /// Upper domain bound.
    pub upper: Real,
    /// Exact slope.
    pub slope: Real,
    /// Exact intercept.
    pub intercept: Real,
}

/// Executable exact two-terminal piecewise-linear current law.
#[derive(Clone, Debug, PartialEq)]
pub struct PiecewiseLinearDevice {
    /// Stable component identity.
    pub component: ComponentId,
    /// Positive voltage/current terminal; `None` means ground.
    pub pos: Option<NetId>,
    /// Negative voltage/current terminal; `None` means ground.
    pub neg: Option<NetId>,
    /// Exact current-law regions, where `i = slope * v + intercept`.
    pub segments: Vec<PiecewiseLinearSegment>,
}

/// Certified active-region solution of a piecewise-linear circuit.
#[derive(Clone, Debug, PartialEq)]
pub struct PiecewiseLinearSolveReport {
    /// Exact linear solution for the selected active regions.
    pub solution: LinearSolveReport,
    /// Selected segment index for each device in input order.
    pub active_segments: Vec<usize>,
    /// One-based enumeration index of the first accepted region. All combinations are examined.
    pub candidates_tried: usize,
    /// Additional nonsingular regions whose complete MNA state equals the selected state.
    pub alternative_regions: usize,
    /// Nonsingular regions with a certified state different from the selected one.
    /// Several of these regions can share the same other state.
    pub distinct_state_regions: usize,
    /// Region systems without a unique linear solution. Their feasible sets are unclassified.
    pub singular_regions: usize,
}

/// Failure to enumerate and certify piecewise-linear active regions.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PiecewiseLinearSolveError {
    /// A device has no segment or has a certified reversed interval.
    InvalidSegments(
        /// Device with absent or reversed segments.
        ComponentId,
    ),
    /// The requested enumeration bound is zero or below the region product.
    CombinationLimit {
        /// Number of Cartesian products of segment choices.
        required: usize,
        /// Maximum supplied by the caller.
        maximum: usize,
    },
    /// The region product exceeds the addressable enumeration count.
    CombinationCountOverflow,
    /// Ordering an authored interval or testing a solved voltage against it was undecidable.
    IndeterminateInterval(
        /// Device whose interval comparison remained undecided.
        ComponentId,
    ),
    /// A later accepted candidate could not be compared with the first complete state.
    IndeterminateStateEquality,
    /// Assembly or exact solution failed for this zero-based enumeration index.
    LinearRegion {
        /// Index with the last device varying fastest.
        ordinal: usize,
        /// Original linear-system diagnostic.
        cause: CircuitError,
    },
    /// Every region had a unique linear solution excluded by at least one device interval.
    NoConsistentRegion,
}

impl Display for PiecewiseLinearSolveError {
    /// Display the region index or component and the underlying diagnostic when available.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidSegments(component) => write!(
                formatter,
                "piecewise-linear component {} has invalid segments",
                component.as_str()
            ),
            Self::CombinationLimit { required, maximum } => write!(
                formatter,
                "piecewise-linear solve needs {required} regions, above limit {maximum}"
            ),
            Self::CombinationCountOverflow => {
                formatter.write_str("piecewise-linear region count exceeds usize")
            }
            Self::IndeterminateInterval(component) => write!(
                formatter,
                "undecided piecewise-linear interval for {}",
                component.as_str()
            ),
            Self::IndeterminateStateEquality => {
                formatter.write_str("undecided equality of piecewise-linear solutions")
            }
            Self::LinearRegion { ordinal, cause } => {
                write!(formatter, "piecewise-linear region {ordinal}: {cause}")
            }
            Self::NoConsistentRegion => {
                formatter.write_str("no consistent piecewise-linear region was found")
            }
        }
    }
}

impl std::error::Error for PiecewiseLinearSolveError {
    /// Expose the original assembly or solve error when a linear region failed.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::LinearRegion { cause, .. } => Some(cause),
            _ => None,
        }
    }
}

/// Enumerates exact active regions and replays every accepted linear solution.
///
/// Enumerate segment choices in input order with the last device varying fastest.
/// Select the first nonsingular state inside every closed interval. Later regions
/// are compared with the full selected voltage and branch-current vector.
/// Singular systems are counted separately. If none succeeds, a singular system
/// precludes a no-solution verdict. Other linear failures and undecided interval
/// or state comparisons retain a typed error. The combination limit bounds the
/// number of linear systems, independently of the cost of each exact solve.
pub fn solve_piecewise_linear(
    nets: Vec<NetId>,
    linear_stamps: &[LinearStamp],
    devices: &[PiecewiseLinearDevice],
    maximum_combinations: usize,
) -> Result<PiecewiseLinearSolveReport, PiecewiseLinearSolveError> {
    let mut combinations = 1_usize;
    for device in devices {
        if device.segments.is_empty() {
            return Err(PiecewiseLinearSolveError::InvalidSegments(
                device.component.clone(),
            ));
        }
        for segment in &device.segments {
            match segment.lower.predicate_cmp(&segment.upper) {
                Some(Ordering::Less | Ordering::Equal) => {}
                Some(Ordering::Greater) => {
                    return Err(PiecewiseLinearSolveError::InvalidSegments(
                        device.component.clone(),
                    ));
                }
                None => {
                    return Err(PiecewiseLinearSolveError::IndeterminateInterval(
                        device.component.clone(),
                    ));
                }
            }
        }
        combinations = combinations
            .checked_mul(device.segments.len())
            .ok_or(PiecewiseLinearSolveError::CombinationCountOverflow)?;
    }
    if maximum_combinations == 0 || combinations > maximum_combinations {
        return Err(PiecewiseLinearSolveError::CombinationLimit {
            required: combinations,
            maximum: maximum_combinations,
        });
    }

    let mut accepted: Option<(LinearSolveReport, Vec<usize>, usize)> = None;
    let mut alternative_regions = 0;
    let mut distinct_state_regions = 0;
    let mut singular_regions = 0;
    let mut first_singular = None;
    for ordinal in 0..combinations {
        let active_segments = decode_region(ordinal, devices);
        let mut stamps = linear_stamps.to_vec();
        for (device, active) in devices.iter().zip(&active_segments) {
            let segment = &device.segments[*active];
            stamps.push(LinearStamp::Conductance {
                component: device.component.clone(),
                part: None,
                pos: device.pos.clone(),
                neg: device.neg.clone(),
                conductance: segment.slope.clone(),
            });
            stamps.push(LinearStamp::CurrentSource {
                component: device.component.clone(),
                pos: device.pos.clone(),
                neg: device.neg.clone(),
                current: segment.intercept.clone(),
            });
        }
        let region_error = |cause| PiecewiseLinearSolveError::LinearRegion { ordinal, cause };
        let system = LinearMnaSystem::from_stamps(nets.clone(), &stamps).map_err(region_error)?;
        let solution = match system.solve_exact() {
            Ok(solution) => solution,
            Err(CircuitError::SingularLinearSystem) => {
                singular_regions += 1;
                first_singular.get_or_insert(ordinal);
                continue;
            }
            Err(cause) => return Err(region_error(cause)),
        };
        let membership = devices
            .iter()
            .zip(&active_segments)
            .map(|(device, active)| {
                let voltage = terminal_voltage(&system, &solution, &device.pos)
                    - terminal_voltage(&system, &solution, &device.neg);
                let segment = &device.segments[*active];
                all_region_conditions(
                    [(&segment.lower, &voltage), (&voltage, &segment.upper)]
                        .into_iter()
                        .map(|(left, right)| {
                            left.predicate_cmp(right)
                                .map(|order| order != Ordering::Greater)
                                .ok_or_else(|| {
                                    PiecewiseLinearSolveError::IndeterminateInterval(
                                        device.component.clone(),
                                    )
                                })
                        }),
                )
            });
        if !all_region_conditions(membership)? {
            continue;
        }
        if let Some((first, _, _)) = &accepted {
            let coordinates = first
                .candidate
                .iter()
                .zip(&solution.candidate)
                .map(|(a, b)| {
                    a.predicate_eq(b)
                        .ok_or(PiecewiseLinearSolveError::IndeterminateStateEquality)
                });
            if all_region_conditions(coordinates)? {
                alternative_regions += 1;
            } else {
                distinct_state_regions += 1;
            }
        } else {
            accepted = Some((solution, active_segments, ordinal + 1));
        }
    }
    let Some((solution, active_segments, candidates_tried)) = accepted else {
        return Err(match first_singular {
            Some(ordinal) => PiecewiseLinearSolveError::LinearRegion {
                ordinal,
                cause: CircuitError::SingularLinearSystem,
            },
            None => PiecewiseLinearSolveError::NoConsistentRegion,
        });
    };
    Ok(PiecewiseLinearSolveReport {
        solution,
        active_segments,
        candidates_tried,
        alternative_regions,
        distinct_state_regions,
        singular_regions,
    })
}

/// Decode a mixed-radix region index using each device’s segment count.
fn decode_region(mut ordinal: usize, devices: &[PiecewiseLinearDevice]) -> Vec<usize> {
    let mut active = vec![0; devices.len()];
    for (slot, device) in devices.iter().enumerate().rev() {
        active[slot] = ordinal % device.segments.len();
        ordinal /= device.segments.len();
    }
    active
}

/// Conjoin exact conditions. Any proved false excludes a region or distinguishes
/// states even when another condition was undecided. Otherwise retain the first error.
fn all_region_conditions(
    conditions: impl IntoIterator<Item = Result<bool, PiecewiseLinearSolveError>>,
) -> Result<bool, PiecewiseLinearSolveError> {
    let mut result = Ok(true);
    for condition in conditions {
        match condition {
            Ok(false) => return Ok(false),
            Err(_) if result.is_ok() => result = condition,
            _ => {}
        }
    }
    result
}

/// Read the assembled net voltage or exact ground from the matching MNA solution.
fn terminal_voltage(
    system: &LinearMnaSystem,
    solution: &LinearSolveReport,
    terminal: &Option<NetId>,
) -> Real {
    let Some(net) = terminal else {
        return Real::zero();
    };
    system
        .unknowns
        .iter()
        .position(
            |unknown| matches!(unknown, MnaUnknown::NetVoltage(candidate) if candidate == net),
        )
        .map(|index| solution.candidate[index].clone())
        .expect("assembled piecewise-linear terminal must have a voltage unknown")
}
