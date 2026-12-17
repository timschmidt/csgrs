//! Strict dimension checks shared by layout admission and fluent declarations.

mod tuning;
/// Conditions checked on pair geometry and tuning declarations.
pub use tuning::{DifferentialPairCheck, TuningCheck};

use super::{
    DifferentialPairId, LayoutValidationIssue, LengthTuningPatternId, NetClass, NetClassId, PcbVia,
    PhaseTuningGroupId, ResolvedNetClass, StackupLayer, ViaId, ViaMaskDisposition, ViaMaskIntent,
    ViaStyle, ViaStyleId,
};
use crate::predicate::{UndecidedOrder, positive, required_order};
use hyperreal::Real;
use hypersolve::work_budget::{BudgetExceeded, exhaustion};

/// Condition required for the copper, drill or surface treatment of a via.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViaCheck {
    /// The land diameter must be positive.
    LandDiameter,
    /// The finished drill diameter must be positive.
    DrillDiameter,
    /// The drill diameter may equal the land diameter but cannot exceed it.
    DrillFit,
    /// The front opening diameter, including twice the radial margin, must be positive.
    FrontOpening,
    /// The back opening diameter, including twice the radial margin, must be positive.
    BackOpening,
}

/// Required sign or order of a routing class parameter.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NetClassCheck {
    /// Positive lower bound on trace width.
    MinimumTraceWidth,
    /// Positive preferred trace width.
    PreferredTraceWidth,
    /// Positive minimum copper clearance.
    MinimumClearance,
    /// Positive preferred via land diameter.
    ViaLandDiameter,
    /// Positive preferred finished via drill diameter.
    ViaDrillDiameter,
    /// Effective drill no larger than the effective land when there is no named style.
    ViaFit,
    /// Positive route length limit.
    MaximumLength,
    /// Positive impedance target in ohms.
    TargetImpedance,
    /// Positive impedance tolerance in ohms.
    ImpedanceTolerance,
}

/// Retained source and exact condition that could not be checked.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LayoutDimension {
    /// Positive thickness of one physical layer, including nonconductors.
    LayerThickness {
        /// Zero-based position in the full stack. Layer names may repeat.
        index: usize,
        /// Authored name at this position.
        name: String,
    },
    /// Land, bore or mask on an authored via.
    Via {
        /// Board transition being validated.
        via: ViaId,
        /// Condition on its local dimensions.
        check: ViaCheck,
    },
    /// Geometry of a named construction, even before assignment to a net.
    ViaStyle {
        /// Definition supplying the geometry.
        style: ViaStyleId,
        /// Condition on the reusable construction.
        check: ViaCheck,
    },
    /// Nominal or reduced geometry of a complementary pair.
    DifferentialPair {
        /// Retained pair supplying the requirement.
        pair: DifferentialPairId,
        /// Sign or strict spacing reduction being checked.
        check: DifferentialPairCheck,
    },
    /// Target, tolerance or serpentine geometry of a length request.
    LengthTuning {
        /// Pattern being admitted or realized.
        pattern: LengthTuningPatternId,
        /// Required length or excursion condition.
        check: TuningCheck,
    },
    /// Skew or clearance limit of a retained group.
    PhaseTuning {
        /// Group being admitted or realized.
        group: PhaseTuningGroupId,
        /// Required group limit.
        check: TuningCheck,
    },
    /// Input of a proposed synthesis, before any group is published.
    TuningSynthesis {
        /// Requested identity, which need not exist on the board.
        group: PhaseTuningGroupId,
        /// Synthesis limit or geometry being checked.
        check: TuningCheck,
    },
    /// Local class dimension or comparison after inheritance.
    NetClass {
        /// Class whose policy is being checked.
        class: NetClassId,
        /// Required sign or effective fit.
        check: NetClassCheck,
    },
}

/// Incomplete check of a board dimension. Proved violations have their
/// own [layout issues](LayoutValidationIssue).
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LayoutDimensionError {
    /// The strict predicate needs additional evidence.
    Undecided {
        /// Source of the missing sign or order.
        dimension: LayoutDimension,
        /// Refinement requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last decision stage reached.
        stage: hyperlimit::Escalation,
    },
    /// The enclosing solver denied work or observed cancellation.
    WorkDenied {
        /// Check that could not complete in this scope.
        dimension: LayoutDimension,
        /// Original refusal, retained for diagnosis and retry.
        error: BudgetExceeded,
    },
}

impl LayoutDimensionError {
    /// Identify the source and requirement for either kind of refusal.
    pub fn dimension(&self) -> &LayoutDimension {
        match self {
            Self::Undecided { dimension, .. } | Self::WorkDenied { dimension, .. } => dimension,
        }
    }
}

impl std::fmt::Display for LayoutDimensionError {
    /// Name the affected datum and the proof or resource needed to proceed.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Undecided {
                dimension,
                needed,
                stage,
            } => write!(f, "{dimension:?} needs {needed:?} at {stage:?}"),
            Self::WorkDenied { dimension, error } => {
                write!(f, "{dimension:?} validation stopped ({error})")
            }
        }
    }
}

impl std::error::Error for LayoutDimensionError {
    /// Preserve solver denial in the diagnostic chain.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied { error, .. } => Some(error),
            Self::Undecided { .. } => None,
        }
    }
}

impl LayoutValidationIssue {
    /// Recover dimension evidence, including the original dedicated
    /// inherited drill comparison diagnostic.
    pub(crate) fn dimension_error(&self) -> Option<LayoutDimensionError> {
        match self {
            Self::Dimension(error) => Some(error.clone()),
            Self::UndecidedViaDimensions {
                class,
                needed,
                stage,
            } => Some(LayoutDimensionError::Undecided {
                dimension: LayoutDimension::NetClass {
                    class: class.clone(),
                    check: NetClassCheck::ViaFit,
                },
                needed: *needed,
                stage: *stage,
            }),
            _ => None,
        }
    }
}

/// Poll before and after one predicate. Construct an owned identity only
/// on failure. A poll does not bound work inside the predicate.
fn check(
    source: impl FnOnce() -> LayoutDimension,
    decide: impl FnOnce() -> Result<bool, UndecidedOrder>,
) -> Result<bool, LayoutDimensionError> {
    if let Some(error) = exhaustion() {
        return Err(LayoutDimensionError::WorkDenied {
            dimension: source(),
            error,
        });
    }
    let result = decide();
    if let Some(error) = exhaustion() {
        return Err(LayoutDimensionError::WorkDenied {
            dimension: source(),
            error,
        });
    }
    result.map_err(
        |UndecidedOrder { needed, stage }| LayoutDimensionError::Undecided {
            dimension: source(),
            needed,
            stage,
        },
    )
}

impl StackupLayer {
    /// Require positive physical thickness independently of the layer role.
    pub(super) fn check_thickness(&self, index: usize) -> Result<bool, LayoutDimensionError> {
        check(
            || LayoutDimension::LayerThickness {
                index,
                name: self.name.clone(),
            },
            || positive(&self.thickness),
        )
    }
}

/// Check positive diameters in land then drill order before comparing them.
fn diameters(
    land: &Real,
    drill: &Real,
    source: impl Fn(ViaCheck) -> LayoutDimension,
) -> Result<bool, LayoutDimensionError> {
    Ok(check(|| source(ViaCheck::LandDiameter), || positive(land))?
        && check(|| source(ViaCheck::DrillDiameter), || positive(drill))?
        && check(
            || source(ViaCheck::DrillFit),
            || required_order(drill, land).map(|o| !o.is_gt()),
        )?)
}

impl ViaMaskIntent {
    /// Check front before back. Only explicit openings use a radial margin.
    fn openings(
        &self,
        land: &Real,
        source: impl Fn(ViaCheck) -> LayoutDimension,
    ) -> Result<bool, LayoutDimensionError> {
        for (side, mask) in [
            (ViaCheck::FrontOpening, &self.front),
            (ViaCheck::BackOpening, &self.back),
        ] {
            if let ViaMaskDisposition::Open { margin } = mask
                && !check(
                    || source(side),
                    || positive(&(land.clone() + margin + margin)),
                )?
            {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

impl PcbVia {
    /// On an existing conductor span, check diameters before mask openings.
    pub(super) fn check_dimensions(&self) -> Result<bool, LayoutDimensionError> {
        let source = |check| LayoutDimension::Via {
            via: self.id.clone(),
            check,
        };
        Ok(
            diameters(&self.land_diameter, &self.drill_diameter, source)?
                && self.mask.openings(&self.land_diameter, source)?,
        )
    }
}

impl ViaStyle {
    /// Named styles check openings first. Preserve an independent diameter
    /// failure even if a mask predicate failed, unless work was denied.
    pub(super) fn has_invalid_dimensions(&self, issues: &mut Vec<LayoutValidationIssue>) -> bool {
        let source = |check| LayoutDimension::ViaStyle {
            style: self.id.clone(),
            check,
        };
        let mask = self.mask.openings(&self.land_diameter, source);
        if matches!(mask, Err(LayoutDimensionError::WorkDenied { .. })) {
            return proved_invalid(mask, issues);
        }
        let sizes = diameters(&self.land_diameter, &self.drill_diameter, source);
        let invalid_mask = proved_invalid(mask, issues);
        proved_invalid(sizes, issues) || invalid_mask
    }
}

/// Append a refusal and return true only for a proved violation. The
/// caller adds the appropriate defect once per group of structural checks.
pub(super) fn proved_invalid(
    result: Result<bool, LayoutDimensionError>,
    issues: &mut Vec<LayoutValidationIssue>,
) -> bool {
    match result {
        Ok(valid) => !valid,
        Err(error) => {
            issues.push(LayoutValidationIssue::Dimension(error));
            false
        }
    }
}

/// Check the same ordered list on a declaration or on a resolved child
/// after an ancestor's dimension was edited. Stop at the first failed sign.
macro_rules! class_signs {
    ($class:ty) => {
        impl $class {
            /// Check positivity of present values in declaration order. The
            /// effective drill-to-land comparison is a separate obligation.
            pub(crate) fn check_dimension_signs(&self) -> Result<bool, LayoutDimensionError> {
                use NetClassCheck::*;
                for (field, value) in [
                    (MinimumTraceWidth, &self.min_trace_width),
                    (PreferredTraceWidth, &self.preferred_trace_width),
                    (MinimumClearance, &self.min_clearance),
                    (ViaLandDiameter, &self.preferred_via_land_diameter),
                    (ViaDrillDiameter, &self.preferred_via_drill_diameter),
                    (MaximumLength, &self.max_length),
                    (TargetImpedance, &self.target_impedance_ohms),
                    (ImpedanceTolerance, &self.impedance_tolerance_ohms),
                ] {
                    if let Some(value) = value
                        && !check(
                            || LayoutDimension::NetClass {
                                class: self.id.clone(),
                                check: field,
                            },
                            || positive(value),
                        )?
                    {
                        return Ok(false);
                    }
                }
                Ok(true)
            }
        }
    };
}
class_signs!(NetClass);
class_signs!(ResolvedNetClass);

impl ResolvedNetClass {
    /// Check an effective diameter pair after inheritance. A named style
    /// supplies its own separately validated drill and land.
    pub(super) fn check_via_fit(self, issues: &mut Vec<LayoutValidationIssue>) {
        if self.preferred_via_style.is_some() {
            return;
        }
        if let (Some(drill), Some(land)) = (
            &self.preferred_via_drill_diameter,
            &self.preferred_via_land_diameter,
        ) {
            match check(
                || LayoutDimension::NetClass {
                    class: self.id.clone(),
                    check: NetClassCheck::ViaFit,
                },
                || required_order(drill, land).map(|o| !o.is_gt()),
            ) {
                Ok(false) => issues.push(LayoutValidationIssue::InvalidNetClassConstraint(self.id)),
                Ok(true) => {}
                Err(LayoutDimensionError::Undecided { needed, stage, .. }) => {
                    issues.push(LayoutValidationIssue::UndecidedViaDimensions {
                        class: self.id,
                        needed,
                        stage,
                    })
                }
                Err(error) => issues.push(LayoutValidationIssue::Dimension(error)),
            }
        }
    }
}
