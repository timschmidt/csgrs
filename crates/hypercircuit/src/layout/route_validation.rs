//! Structural admission of a retained trace before routing or materialization.

use super::{
    LayoutValidationIssue, PcbRoute, PcbRouteSegment, RouteId, UndecidedOrder, required_order,
};
use hyperlimit::{PredicateOutcome, Sign, classify_real_sign};
use hypersolve::work_budget::{BudgetExceeded, WorkKind, consume};
use std::cmp::Ordering;

/// Strict predicate required to admit an existing copper path.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RouteCheck {
    /// The full copper width must be strictly positive.
    PositiveWidth,
    /// Both coordinates of the meeting endpoints must agree.
    Junction {
        /// Zero-based index of the segment ending at this junction.
        preceding: usize,
    },
    /// A positive inner radius requires width strictly below the arc diameter.
    ArcWidth {
        /// Zero-based index in the complete mixed segment list.
        segment: usize,
    },
}

/// A missing proof or work denial during structural route validation.
/// Proved defects have separate [layout issues](LayoutValidationIssue).
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RouteGeometryError {
    /// Hyperlimit could not decide a required comparison under strict policy.
    Undecided {
        /// Path requiring the proof.
        route: RouteId,
        /// Geometric condition still open.
        check: RouteCheck,
        /// Requested refinement or missing capability.
        needed: hyperlimit::RefinementNeed,
        /// Last decision stage reached.
        stage: hyperlimit::Escalation,
    },
    /// An enclosing solver scope stopped the route check.
    WorkDenied {
        /// Path whose validation could not finish.
        route: RouteId,
        /// Original work limit or cancellation receipt.
        error: BudgetExceeded,
    },
}

impl RouteGeometryError {
    /// Return the path that needs a new proof or a fresh work scope.
    pub fn route(&self) -> &RouteId {
        match self {
            Self::Undecided { route, .. } | Self::WorkDenied { route, .. } => route,
        }
    }
}

impl std::fmt::Display for RouteGeometryError {
    /// Identify the path and the comparison or work limit that stopped admission.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let id = self.route().as_str();
        match self {
            Self::Undecided {
                check,
                needed,
                stage,
                ..
            } => write!(f, "route {id} needs {needed:?} at {stage:?} for {check:?}"),
            Self::WorkDenied { error, .. } => write!(f, "route {id} validation stopped ({error})"),
        }
    }
}

impl std::error::Error for RouteGeometryError {
    /// Expose the enclosing solver receipt when work stopped.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied { error, .. } => Some(error),
            Self::Undecided { .. } => None,
        }
    }
}

impl PcbRoute {
    /// Check width, then junctions in x/y order, then bend diameters.
    /// Within each group keep the first defect or missing proof. Preserve
    /// independent findings in later groups unless the solver stops work.
    pub(super) fn validate_geometry(
        &self,
        issues: &mut Vec<LayoutValidationIssue>,
    ) -> Result<(), BudgetExceeded> {
        consume(WorkKind::Cancellation, 0)?;
        let mut record = |check, result| -> Result<bool, BudgetExceeded> {
            consume(WorkKind::Cancellation, 0)?;
            match result {
                Ok(true) => return Ok(true),
                Ok(false) => issues.push(match check {
                    RouteCheck::PositiveWidth => {
                        LayoutValidationIssue::NonPositiveRouteWidth(self.id.clone())
                    }
                    RouteCheck::Junction { .. } => {
                        LayoutValidationIssue::DisconnectedRoute(self.id.clone())
                    }
                    RouteCheck::ArcWidth { .. } => {
                        LayoutValidationIssue::InvalidRouteArcWidth(self.id.clone())
                    }
                }),
                Err(UndecidedOrder { needed, stage }) => issues.push(
                    LayoutValidationIssue::RouteGeometry(RouteGeometryError::Undecided {
                        route: self.id.clone(),
                        check,
                        needed,
                        stage,
                    }),
                ),
            }
            Ok(false)
        };
        let positive = match classify_real_sign(&self.width, crate::PREDICATE_POLICY) {
            PredicateOutcome::Decided { value, .. } => Ok(value == Sign::Positive),
            PredicateOutcome::Unknown { needed, stage } => Err(UndecidedOrder { needed, stage }),
        };
        record(RouteCheck::PositiveWidth, positive)?;
        'joints: for (preceding, pair) in self.segments.windows(2).enumerate() {
            let end = pair[0].end();
            let start = pair[1].start();
            let check = RouteCheck::Junction { preceding };
            for (left, right) in [(&end.x, &start.x), (&end.y, &start.y)] {
                if !record(check, required_order(left, right).map(Ordering::is_eq))? {
                    break 'joints;
                }
            }
        }
        for (segment, piece) in self.segments.iter().enumerate() {
            if let PcbRouteSegment::CircularArc(arc) = piece {
                let diameter = arc.radius().clone() + arc.radius().clone();
                if !record(
                    RouteCheck::ArcWidth { segment },
                    required_order(&self.width, &diameter).map(Ordering::is_lt),
                )? {
                    break;
                }
            }
        }
        Ok(())
    }
}
