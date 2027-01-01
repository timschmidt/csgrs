//! Domain residual builders lowered into `hypersolve`.
//!
//! `hyperpath` owns PCB, routing, and CAM semantics. These helpers build exact
//! solver residuals for proposal/replay stages while leaving accepted geometry
//! and topology certification in path and predicate modules.

use hyperlimit::Point2;
use hyperreal::Real;
use hypersolve::{
    CandidateCertificationReport, Constraint, ConstraintKind, Expr, SolverPoint2, VariableId,
    squared_distance_expr,
};

/// Check an all-active path model's retained rows in construction order.
/// Hypersolve owns the status and count checks. The path model also knows
/// which constraints must be present. Neither check re-evaluates expressions.
pub(crate) fn replay_satisfied(
    report: &CandidateCertificationReport,
    kinds: &[ConstraintKind],
) -> bool {
    report.rows.len() == kinds.len()
        && report.all_satisfied()
        && report
            .rows
            .iter()
            .zip(kinds)
            .enumerate()
            .all(|(i, (row, kind))| {
                row.constraint_index == i && row.kind == *kind && row.signed_residual.is_some()
            })
}

/// Locate the first failed, missing or extra record in an ordered replay.
pub(crate) fn first_incomplete_row<T>(
    rows: &[T],
    expected: usize,
    failed: impl Fn(usize, &T) -> bool,
) -> Option<usize> {
    rows.iter()
        .take(expected)
        .enumerate()
        .position(|(i, row)| failed(i, row))
        .or_else(|| (rows.len() != expected).then_some(rows.len().min(expected)))
}

/// Collection of residuals produced by a PCB-specific model builder.
#[derive(Clone, Debug, Default)]
pub struct PcbConstraintSet {
    /// Constraints in stable construction order.
    pub constraints: Vec<Constraint>,
}

impl PcbConstraintSet {
    /// Append one constraint.
    pub fn push(&mut self, constraint: Constraint) {
        self.constraints.push(constraint);
    }

    /// Return whether no constraints have been added.
    pub fn is_empty(&self) -> bool {
        self.constraints.is_empty()
    }
}

/// Require squared center distance to be at least the square of the clearance.
/// Supply a nonnegative clearance. Squaring erases its sign. Converting an
/// edge-to-edge rule to a center distance is the caller's responsibility.
pub fn center_clearance_squared_constraint(
    name: impl Into<String>,
    first: SolverPoint2,
    second: SolverPoint2,
    required_clearance: Real,
) -> Constraint {
    let required_squared = required_clearance.clone() * required_clearance;
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: squared_distance_expr(first, second) - Expr::real(required_squared),
        weight: Real::one(),
        active: true,
    }
}

/// Require the first length minus the second to equal the signed target skew.
pub fn differential_pair_skew_equation(
    name: impl Into<String>,
    first_length: Expr,
    second_length: Expr,
    target_skew: Real,
) -> Constraint {
    Constraint::equality(name, first_length - second_length - Expr::real(target_skew))
}

/// Axis-aligned corner pair used in scalar replay. The caller supplies
/// componentwise ordered corners, including equality for a collapsed extent.
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularRegion {
    /// Exact minimum corner.
    pub min: Point2,
    /// Exact maximum corner.
    pub max: Point2,
}

impl RectangularRegion {
    /// Store both corners in the supplied order without checking or sorting them.
    pub const fn new(min: Point2, max: Point2) -> Self {
        Self { min, max }
    }

    /// Return the exact symbolic area expression `(max.x-min.x)*(max.y-min.y)`.
    pub fn area_expr(&self) -> Expr {
        rectangle_area_expr(&self.min, &self.max)
    }
}

/// Collection of residuals produced by a toolpath model builder.
#[derive(Clone, Debug, Default)]
pub struct ToolpathConstraintSet {
    /// Constraints in stable construction order.
    pub constraints: Vec<Constraint>,
}

impl ToolpathConstraintSet {
    /// Append one constraint.
    pub fn push(&mut self, constraint: Constraint) {
        self.constraints.push(constraint);
    }

    /// Return whether no constraints have been added.
    pub fn is_empty(&self) -> bool {
        self.constraints.is_empty()
    }
}

/// Require `current_length + extra_length = target_length` at the given
/// variable ID. The caller supplies the binding. This single row allows
/// negative extensions. [`crate::length_match_problem`] also constrains
/// the extension to be nonnegative.
pub fn length_match_equation(
    name: impl Into<String>,
    current_length: Real,
    extra_length: VariableId,
    target_length: Real,
) -> Constraint {
    Constraint::equality(
        name,
        Expr::real(current_length) + Expr::symbol(extra_length.into(), "extra_length")
            - Expr::real(target_length),
    )
}

/// Build the constant-feed equality `path_length - feed_rate * time = 0`.
/// The caller supplies consistent units, a positive feed and a binding for
/// nonnegative traversal time. A negative residual means the proposed
/// duration would carry the tool beyond the specified distance.
pub fn constant_feed_time_equation(
    name: impl Into<String>,
    path_length: Real,
    feed_rate: Real,
    time: VariableId,
) -> Constraint {
    Constraint::equality(
        name,
        Expr::real(path_length) - Expr::real(feed_rate) * Expr::symbol(time.into(), "time"),
    )
}

/// Build the four-phase jerk-limited S-curve residual.
///
/// The retained profile is the symmetric rest-to-rest sequence `+j, -j, -j,
/// +j` with equal quarter-duration phases. For total time `T`, path length
/// `L`, and jerk magnitude `j`, exact integration gives `L = j*T^3/32`.
/// Returning the denominator-free residual `j*T^3 - 32*L = 0` keeps the
/// equation free of division by 32. The caller checks the
/// motion domain and any acceleration or speed caps.
pub fn symmetric_jerk_limited_feed_time_equation(
    name: impl Into<String>,
    path_length: Real,
    jerk: Real,
    time: VariableId,
) -> Constraint {
    let time_expr = Expr::symbol(time.into(), "time");
    Constraint::equality(
        name,
        Expr::real(jerk) * time_expr.clone() * time_expr.clone() * time_expr
            - Expr::real(Real::from(32) * path_length),
    )
}

/// Replay a candidate displacement from the supplied source point. In order,
/// require its squared norm to equal `distance_squared`, its tangent component
/// to vanish, and its dot product with the side normal to be nonnegative.
/// The caller establishes that the point and tangent belong to the intended
/// span and supplies a nonzero tangent and matching oriented normal.
pub fn bezier_offset_sample_constraints(
    name_prefix: impl AsRef<str>,
    candidate: SolverPoint2,
    source_point: Point2,
    tangent: Point2,
    side_normal: Point2,
    distance_squared: Real,
) -> ToolpathConstraintSet {
    let prefix = name_prefix.as_ref();
    let dx = candidate.x_expr() - Expr::real(source_point.x);
    let dy = candidate.y_expr() - Expr::real(source_point.y);
    let tangent_x = Expr::real(tangent.x);
    let tangent_y = Expr::real(tangent.y);
    let normal_x = Expr::real(side_normal.x);
    let normal_y = Expr::real(side_normal.y);
    let mut set = ToolpathConstraintSet::default();
    set.push(Constraint::equality(
        format!("{prefix} offset distance"),
        dx.clone() * dx.clone() + dy.clone() * dy.clone() - Expr::real(distance_squared),
    ));
    set.push(Constraint::equality(
        format!("{prefix} tangent perpendicular"),
        dx.clone() * tangent_x + dy.clone() * tangent_y,
    ));
    set.push(Constraint {
        name: format!("{prefix} retained side"),
        kind: ConstraintKind::GreaterOrEqual,
        residual: dx * normal_x + dy * normal_y,
        weight: Real::one(),
        active: true,
    });
    set
}

/// Require the product of the two signed extents to equal the expected area.
pub fn rectangular_region_area_equation(
    name: impl Into<String>,
    region: RectangularRegion,
    expected_area: Real,
) -> Constraint {
    Constraint::equality(name, region.area_expr() - Expr::real(expected_area))
}

/// Require the inner minimum to lie above the outer minimum and its maximum
/// below the outer maximum, componentwise, allowing boundary contact.
/// Rows are lower X, lower Y, upper X and upper Y, in that order.
/// Hypersolve reports a positive signed residual for each protruding side.
pub fn rectangular_region_containment_constraints(
    name_prefix: impl AsRef<str>,
    inner: RectangularRegion,
    outer: RectangularRegion,
) -> ToolpathConstraintSet {
    let prefix = name_prefix.as_ref();
    let mut set = ToolpathConstraintSet::default();
    set.push(greater_or_equal(
        format!("{prefix} min x inside"),
        Expr::real(inner.min.x) - Expr::real(outer.min.x),
    ));
    set.push(greater_or_equal(
        format!("{prefix} min y inside"),
        Expr::real(inner.min.y) - Expr::real(outer.min.y),
    ));
    set.push(greater_or_equal(
        format!("{prefix} max x inside"),
        Expr::real(outer.max.x) - Expr::real(inner.max.x),
    ));
    set.push(greater_or_equal(
        format!("{prefix} max y inside"),
        Expr::real(outer.max.y) - Expr::real(inner.max.y),
    ));
    set
}

/// Subtract the optional removed area and each retained piece area from the
/// subject area and require zero. Callers establish containment, disjoint
/// interiors and coverage separately before interpreting this as a partition.
///
/// A positive residual means the reported areas fall short of the subject.
/// An empty remainder contributes nothing. A single rectangular cut can
/// produce up to four strips. Each is subtracted directly in input order.
/// For larger partitions the remaining areas are added in successively
/// larger balanced blocks before subtraction. This keeps solver tree depth
/// logarithmic even for an iterator of unknown length. Exact grouping
/// can affect which symbolic cancellations a bounded replay can prove.
pub fn rectangular_difference_area_equation(
    name: impl Into<String>,
    subject: RectangularRegion,
    removed: Option<RectangularRegion>,
    remainder: impl IntoIterator<Item = RectangularRegion>,
) -> Constraint {
    let mut residual = subject.area_expr();
    if let Some(removed) = removed {
        residual = residual - removed.area_expr();
    }
    let mut pieces = remainder.into_iter().fuse();
    for piece in pieces.by_ref().take(4) {
        residual = residual - piece.area_expr();
    }
    let mut depth = 1;
    while let Some(block) = area_block(&mut pieces, depth) {
        residual = residual - block;
        depth += 1;
    }
    Constraint::equality(name, residual)
}

/// Consume up to 2^depth consecutive areas, pairing equal-size subtrees.
/// A final short block stops at the first exhausted leaf. No padding,
/// size hint or temporary list of pieces is needed.
fn area_block(pieces: &mut impl Iterator<Item = RectangularRegion>, depth: usize) -> Option<Expr> {
    if depth == 0 {
        return pieces.next().map(|piece| piece.area_expr());
    }
    let left = area_block(pieces, depth - 1)?;
    Some(match area_block(pieces, depth - 1) {
        Some(right) => left + right,
        None => left,
    })
}

/// Form the signed extent product directly from the two stored corners.
fn rectangle_area_expr(min: &Point2, max: &Point2) -> Expr {
    (Expr::real(max.x.clone()) - Expr::real(min.x.clone()))
        * (Expr::real(max.y.clone()) - Expr::real(min.y.clone()))
}

/// Retain one active, unit-weight row whose residual must be nonnegative.
fn greater_or_equal(name: impl Into<String>, residual: Expr) -> Constraint {
    Constraint {
        name: name.into(),
        kind: ConstraintKind::GreaterOrEqual,
        residual,
        weight: Real::one(),
        active: true,
    }
}
