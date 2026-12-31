//! Directional support bounds, source witnesses, and retained-report regressions.
//!
//! Fixed integer/rational fixtures exercise slab projection, point and plane
//! classification, conservative AABB relations, and selected report mutations.
//! Report construction and replay on these rational controls require certified decisions
//! under APPROXIMATE_512.
//! Replay means validation against in-process sources; no serialization is used.
//! Mutation coverage is the explicit cases below, not every possible forgery.

use hyperlimit::{
    ConvexPointLocation, HalfspaceFeasibilityReport, Plane3, Point3, PredicatePolicy, SupportDop3,
    SupportDopAabb3ValidationError, SupportDopAxis3, SupportDopExpansionKind,
    SupportDopExpansionReport, SupportDopPlane3ValidationError, SupportDopPlaneRelation,
    SupportDopRelation, SupportDopValidationError, SupportSlab3, WitnessedSupportDop3,
    support_dop3_from_points,
};
use hyperreal::{Rational, Real};

#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

/// Policy for the fixed support fixtures; permits an approximate terminal without requiring it.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Convert an integer to an exact scalar.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Construct an exact fraction; panic if its denominator is zero.
fn q(num: i64, den: u64) -> Real {
    Real::from(Rational::fraction(num, den).expect("test rational denominator is nonzero"))
}

/// Assemble a spatial point from the supplied exact scalar expressions.
fn p(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Build a spatial point by exact conversion of three integer coordinates.
fn pi(x: i64, y: i64, z: i64) -> Point3 {
    p(r(x), r(y), r(z))
}

/// Check extrema indices for x, y, and x+y projections of four source points.
///
/// The x+y bounds must be zero and six. Source count and slab count are checked;
/// the construction must carry a certified receipt.
#[test]
fn support_dop_build_records_exact_support_witnesses() {
    let axes = vec![pi(1, 0, 0), pi(0, 1, 0), pi(1, 1, 0)];
    let points = vec![pi(0, 0, 0), pi(4, 1, 0), pi(1, 5, 0), pi(-2, 3, 0)];

    let dop = certified(support_dop3_from_points(&axes, &points, POLICY));

    assert_eq!(dop.source_point_count(), points.len());
    assert_eq!(dop.slabs().len(), axes.len());
    assert_eq!(dop.slabs()[0].min_witness, Some(3));
    assert_eq!(dop.slabs()[0].max_witness, Some(1));
    assert_eq!(dop.slabs()[1].min_witness, Some(0));
    assert_eq!(dop.slabs()[1].max_witness, Some(2));
    assert_eq!(dop.slabs()[2].min_witness, Some(0));
    assert_eq!(dop.slabs()[2].max_witness, Some(2));
    assert_eq!(dop.slabs()[2].min, r(0));
    assert_eq!(dop.slabs()[2].max, r(6));
}

/// Require Inside, Boundary, and Outside for three queries against tetrahedral support slabs.
///
/// The axes constrain x/y/z and x+y+z. Assertions check decided location values.
#[test]
fn support_dop_classifies_point_inside_boundary_and_outside_exactly() {
    let axes = vec![pi(1, 0, 0), pi(0, 1, 0), pi(0, 0, 1), pi(1, 1, 1)];
    let points = vec![pi(0, 0, 0), pi(4, 0, 0), pi(0, 4, 0), pi(0, 0, 4)];
    let dop = certified(SupportDop3::from_points(&axes, &points, POLICY));

    assert_eq!(
        dop.classify_point(&pi(1, 1, 1), POLICY).value(),
        Some(ConvexPointLocation::Inside)
    );
    assert_eq!(
        dop.classify_point(&pi(0, 2, 1), POLICY).value(),
        Some(ConvexPointLocation::Boundary)
    );
    assert_eq!(
        dop.classify_point(&pi(2, 2, 2), POLICY).value(),
        Some(ConvexPointLocation::Outside)
    );
}

/// Check conservative overlap, boundary touch, and separation for three AABB queries.
///
/// The slabs constrain x, y, and x+y; z remains unbounded. These are directional
/// interval-relation labels, not a general exact solid-intersection oracle.
#[test]
fn support_dop_aabb_relation_uses_exact_projection_intervals() {
    let dop = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(0), r(4)),
        SupportSlab3::new(pi(0, 1, 0), r(0), r(4)),
        SupportSlab3::new(pi(1, 1, 0), r(0), r(6)),
    ]);

    assert_eq!(
        dop.classify_aabb3(&pi(1, 1, 0), &pi(2, 2, 1), POLICY)
            .value(),
        Some(SupportDopRelation::ConservativeOverlap)
    );
    assert_eq!(
        dop.classify_aabb3(&pi(4, 1, 0), &pi(5, 2, 1), POLICY)
            .value(),
        Some(SupportDopRelation::BoundaryTouch)
    );
    assert_eq!(
        dop.classify_aabb3(&pi(5, 1, 0), &pi(6, 2, 1), POLICY)
            .value(),
        Some(SupportDopRelation::Separated)
    );
}

/// Check all three slab reports and selected projection intervals for a boundary query.
///
/// The x interval is `[4, 5]` and x+y interval is `[5, 7]`. Validation against the
/// same source DOP/box must succeed, and the direct relation must match.
#[test]
fn support_dop_aabb_report_retains_boundary_projection_evidence() {
    let dop = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(0), r(4)),
        SupportSlab3::new(pi(0, 1, 0), r(0), r(4)),
        SupportSlab3::new(pi(1, 1, 0), r(0), r(6)),
    ]);
    let min = pi(4, 1, 0);
    let max = pi(5, 2, 1);

    let report = certified(dop.classify_aabb3_report(&min, &max, POLICY));

    assert_eq!(report.relation, SupportDopRelation::BoundaryTouch);
    assert_eq!(report.terminal_slab, None);
    assert_eq!(report.slab_reports.len(), 3);
    assert_eq!(report.slab_reports[0].query_min, Some(r(4)));
    assert_eq!(report.slab_reports[0].query_max, Some(r(5)));
    assert_eq!(
        report.slab_reports[0].relation,
        SupportDopRelation::BoundaryTouch
    );
    assert_eq!(report.slab_reports[2].query_min, Some(r(5)));
    assert_eq!(report.slab_reports[2].query_max, Some(r(7)));
    assert_eq!(
        certified(report.replay(Some((&dop, &min, &max)), POLICY)),
        Ok(())
    );
    assert_eq!(
        dop.classify_aabb3(&min, &max, POLICY).value(),
        Some(report.relation)
    );
}

/// Require one retained report and terminal index zero when the x slab separates.
///
/// The projected interval must be `[5, 6]`; source replay must accept the report.
#[test]
fn support_dop_aabb_report_stops_at_first_separating_slab() {
    let dop = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(0), r(4)),
        SupportSlab3::new(pi(0, 1, 0), r(0), r(4)),
    ]);
    let min = pi(5, 1, 0);
    let max = pi(6, 2, 1);

    let report = certified(dop.classify_aabb3_report(&min, &max, POLICY));

    assert_eq!(report.relation, SupportDopRelation::Separated);
    assert_eq!(report.terminal_slab, Some(0));
    assert_eq!(report.slab_reports.len(), 1);
    assert_eq!(report.slab_reports[0].query_min, Some(r(5)));
    assert_eq!(report.slab_reports[0].query_max, Some(r(6)));
    assert_eq!(
        report.slab_reports[0].relation,
        SupportDopRelation::Separated
    );
    assert_eq!(
        certified(report.replay(Some((&dop, &min, &max)), POLICY)),
        Ok(())
    );
}

/// Require early Degenerate for an inverted first slab, with no query interval retained.
///
/// The single report must identify terminal slab zero and pass source validation.
#[test]
fn support_dop_aabb_report_records_invalid_retained_slab_as_degenerate() {
    let dop = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(4), r(0)),
        SupportSlab3::new(pi(0, 1, 0), r(0), r(4)),
    ]);
    let min = pi(1, 1, 0);
    let max = pi(2, 2, 1);

    let report = certified(dop.classify_aabb3_report(&min, &max, POLICY));

    assert_eq!(report.relation, SupportDopRelation::Degenerate);
    assert_eq!(report.terminal_slab, Some(0));
    assert_eq!(report.slab_reports.len(), 1);
    assert_eq!(report.slab_reports[0].query_min, None);
    assert_eq!(report.slab_reports[0].query_max, None);
    assert_eq!(
        certified(report.replay(Some((&dop, &min, &max)), POLICY)),
        Ok(())
    );
}

/// Require distinct validation errors for a forged overall relation and a removed slab report.
#[test]
fn support_dop_aabb_report_rejects_forged_relations_and_missing_evidence() {
    let dop = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(0), r(4)),
        SupportSlab3::new(pi(0, 1, 0), r(0), r(4)),
    ]);
    let min = pi(1, 1, 0);
    let max = pi(2, 2, 1);
    let report = certified(dop.classify_aabb3_report(&min, &max, POLICY));

    let mut forged = report.clone();
    forged.relation = SupportDopRelation::Separated;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::RelationMismatch)
    );

    let mut truncated = report;
    truncated.slab_reports.pop();
    assert_eq!(
        certified(truncated.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::MissingSlabEvidence)
    );
}

/// Check a unit cube below/above external planes and intersecting tangent/crossing planes.
///
/// The tangent x = 1 report retains six slab halfspaces and feasible reports for
/// both closed sides. Tangent and diagonal crossing reports must replay against
/// sources. Here strict sides describes geometry, not the selected policy.
#[test]
fn support_dop_plane_report_classifies_strict_sides_and_intersections() {
    let dop = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(0), r(1)),
        SupportSlab3::new(pi(0, 1, 0), r(0), r(1)),
        SupportSlab3::new(pi(0, 0, 1), r(0), r(1)),
    ]);

    let below_plane = Plane3::new(pi(1, 0, 0), r(-2));
    assert_eq!(
        dop.classify_plane3(&below_plane, POLICY).value(),
        Some(SupportDopPlaneRelation::Below)
    );
    let above_plane = Plane3::new(pi(1, 0, 0), r(1));
    assert_eq!(
        dop.classify_plane3(&above_plane, POLICY).value(),
        Some(SupportDopPlaneRelation::Above)
    );

    let tangent_plane = Plane3::new(pi(1, 0, 0), r(-1));
    let tangent = certified(dop.classify_plane3_report(&tangent_plane, POLICY));
    assert_eq!(tangent.relation, SupportDopPlaneRelation::Intersecting);
    assert_eq!(tangent.slab_halfspaces.len(), 6);
    assert!(
        tangent
            .below_feasibility
            .as_ref()
            .expect("below side report")
            .is_feasible()
    );
    assert!(
        tangent
            .above_feasibility
            .as_ref()
            .expect("above side report")
            .is_feasible()
    );
    assert_eq!(
        certified(tangent.replay(Some((&dop, &tangent_plane)), POLICY)),
        Ok(())
    );

    let crossing_plane = Plane3::new(pi(1, 1, 1), q(-3, 2));
    let crossing = certified(dop.classify_plane3_report(&crossing_plane, POLICY));
    assert_eq!(crossing.relation, SupportDopPlaneRelation::Intersecting);
    assert_eq!(
        certified(crossing.replay(Some((&dop, &crossing_plane)), POLICY)),
        Ok(())
    );
}

/// Distinguish inverted bounds from contradictory valid slabs within Degenerate reports.
///
/// Invalid bounds retain no carrier feasibility. Incompatible x = 0 and x = 1
/// slabs retain an infeasible carrier and no side reports. Both source replays
/// must accept their respective report structures.
#[test]
fn support_dop_plane_report_detects_invalid_and_infeasible_carriers() {
    let invalid = SupportDop3::from_slabs(vec![SupportSlab3::new(pi(1, 0, 0), r(2), r(1))]);
    let plane = Plane3::new(pi(1, 0, 0), r(0));
    let invalid_report = certified(invalid.classify_plane3_report(&plane, POLICY));
    assert_eq!(invalid_report.relation, SupportDopPlaneRelation::Degenerate);
    assert!(invalid_report.carrier_feasibility.is_none());
    assert_eq!(
        certified(invalid_report.replay(Some((&invalid, &plane)), POLICY)),
        Ok(())
    );

    let infeasible = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(0), r(0)),
        SupportSlab3::new(pi(1, 0, 0), r(1), r(1)),
    ]);
    let infeasible_report = certified(infeasible.classify_plane3_report(&plane, POLICY));
    assert_eq!(
        infeasible_report.relation,
        SupportDopPlaneRelation::Degenerate
    );
    assert!(
        !infeasible_report
            .carrier_feasibility
            .as_ref()
            .expect("carrier feasibility report")
            .is_feasible()
    );
    assert!(infeasible_report.below_feasibility.is_none());
    assert!(infeasible_report.above_feasibility.is_none());
    assert_eq!(
        certified(infeasible_report.replay(Some((&infeasible, &plane)), POLICY)),
        Ok(())
    );
}

/// Reject a forged Intersecting label and a missing below-side feasibility report.
#[test]
fn support_dop_plane_report_rejects_forged_side_evidence() {
    let dop = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(0), r(1)),
        SupportSlab3::new(pi(0, 1, 0), r(0), r(1)),
    ]);
    let plane = Plane3::new(pi(1, 0, 0), r(-2));
    let report = certified(dop.classify_plane3_report(&plane, POLICY));
    assert_eq!(report.relation, SupportDopPlaneRelation::Below);

    let mut forged = report.clone();
    forged.relation = SupportDopPlaneRelation::Intersecting;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::RelationMismatch)
    );

    let mut missing_side = report;
    missing_side.below_feasibility = None;
    assert_eq!(
        certified(missing_side.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::MissingSideFeasibility)
    );
}

/// Compare optional point labels for four samples after negating an axis and swapping bounds.
///
/// The slabs encode the same `0 <= x <= 4` set. The assertions compare optional
/// values and do not independently require decided outcomes or universal set equality.
#[test]
fn support_dop_reversed_axis_preserves_same_closed_region() {
    let positive = SupportDop3::from_slabs(vec![SupportSlab3::new(pi(1, 0, 0), r(0), r(4))]);
    let negative = SupportDop3::from_slabs(vec![SupportSlab3::new(pi(-1, 0, 0), r(-4), r(0))]);

    for point in [pi(0, 0, 0), pi(2, 0, 0), pi(4, 0, 0), pi(5, 0, 0)] {
        assert_eq!(
            positive.classify_point(&point, POLICY).value(),
            negative.classify_point(&point, POLICY).value()
        );
    }
}

/// Distinguish x = 1/2 from the upper boundary at `1/2 + 2^-1074`.
///
/// The subnormal is imported before addition in `Real`, preserving the separation
/// that binary64 addition to one half would lose.
#[test]
fn support_dop_keeps_dyadic_f64_imports_exact_at_boundaries() {
    let tiny = Real::try_from(f64::from_bits(1)).expect("subnormal dyadic imports exactly");
    let axis = p(r(1), r(0), r(0));
    let dop = SupportDop3::from_slabs(vec![SupportSlab3::new(axis, r(0), q(1, 2) + tiny.clone())]);

    assert_eq!(
        dop.classify_point(&p(q(1, 2), r(0), r(0)), POLICY).value(),
        Some(ConvexPointLocation::Inside)
    );
    assert_eq!(
        dop.classify_point(&p(q(1, 2) + tiny, r(0), r(0)), POLICY)
            .value(),
        Some(ConvexPointLocation::Boundary)
    );
}

/// Require Degenerate for point and AABB queries against one inverted x slab.
#[test]
fn support_dop_reports_inverted_explicit_slabs_as_degenerate() {
    let dop = SupportDop3::from_slabs(vec![SupportSlab3::new(pi(1, 0, 0), r(4), r(0))]);

    assert_eq!(
        dop.classify_point(&pi(2, 0, 0), POLICY).value(),
        Some(ConvexPointLocation::Degenerate)
    );
    assert_eq!(
        dop.classify_aabb3(&pi(1, 0, 0), &pi(2, 0, 0), POLICY)
            .value(),
        Some(SupportDopRelation::Degenerate)
    );
}

/// Check axis catalogs, expansion metadata, projected margins, and selected invalid reports.
///
/// Orthogonal axes validate; the zero axis fails. The 26-DOP catalog must have 13
/// nonzero, pairwise unequal direction records. A margin of two extends x extrema
/// -2 and 4 to -4 and 6, retaining witness indices. Negative and inconsistent
/// expansion metadata must fail. These checks do not serialize or measure loss.
#[test]
fn witnessed_axis_and_expansion_metadata_contracts_are_replayable() {
    let orthogonal = SupportDopAxis3::orthogonal_axes();
    assert_eq!(
        orthogonal.map(|axis| axis.direction),
        [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    );
    for axis in orthogonal {
        assert!(axis.is_nonzero());
        assert_eq!(axis.validate(), Ok(()));
        assert_eq!(axis.to_point3().structural_facts().known_nonzero_count(), 1);
    }
    assert_eq!(
        SupportDopAxis3::new([0, 0, 0]).validate(),
        Err(SupportDopValidationError::ZeroAxis)
    );

    let kdop26 = SupportDopAxis3::kdop26_axes();
    assert_eq!(kdop26.len(), 13);
    assert!(kdop26.iter().all(|axis| axis.is_nonzero()));
    for (index, axis) in kdop26.iter().enumerate() {
        assert!(!kdop26[..index].contains(axis));
    }

    let exact = SupportDopExpansionReport::exact(1);
    assert_eq!(exact.kind, SupportDopExpansionKind::None);
    assert_eq!(certified(exact.replay(POLICY)), Ok(()));

    let rounded = SupportDopExpansionReport::integer_grid_rounding(1, r(2));
    assert_eq!(rounded.kind, SupportDopExpansionKind::IntegerGridRounding);
    assert_eq!(rounded.expanded_slabs, 1);
    assert_eq!(certified(rounded.replay(POLICY)), Ok(()));

    let lossy = SupportDopExpansionReport::lossy_adapter(1);
    assert_eq!(lossy.kind, SupportDopExpansionKind::LossyAdapter);
    assert_eq!(certified(lossy.replay(POLICY)), Ok(()));

    let points = [pi(-2, 0, 0), pi(4, 0, 0), pi(1, 0, 0)];
    let dop = certified(WitnessedSupportDop3::build(
        &points,
        &[SupportDopAxis3::new([1, 0, 0])],
        Some(rounded.clone()),
        POLICY,
    ))
    .unwrap();
    for policy in [PredicatePolicy::STRICT, POLICY] {
        let bounds = |report: &SupportDopExpansionReport| {
            certified(dop.slabs[0].expanded_bounds(report, policy))
        };
        assert_eq!(bounds(&rounded), Ok([r(-4), r(6)]));
        assert_eq!(bounds(&exact), Ok([r(-2), r(4)]));
        assert_eq!(bounds(&lossy), Ok([r(-2), r(4)]));
        assert_eq!(
            bounds(&SupportDopExpansionReport::exact(0)),
            Err(SupportDopValidationError::ExpansionAxisCountMismatch)
        );
        let mut edited = rounded.clone();
        edited.expansion = r(-1);
        assert_eq!(
            bounds(&edited),
            Err(SupportDopValidationError::NegativeExpansion)
        );
        edited.expansion = r(2);
        edited.expanded_slabs = 0;
        assert_eq!(
            bounds(&edited),
            Err(SupportDopValidationError::ExpansionKindMismatch)
        );
        let mut slab = dop.slabs[0].clone();
        slab.axis = SupportDopAxis3::new([0; 3]);
        assert_eq!(
            certified(slab.expanded_bounds(&rounded, policy)),
            Err(SupportDopValidationError::ZeroAxis)
        );
    }
    assert_eq!(dop.slabs[0].to_support_slab3().min_witness, Some(0));
    assert_eq!(dop.slabs[0].to_support_slab3().max_witness, Some(1));

    assert_eq!(
        certified(SupportDopExpansionReport::integer_grid_rounding(1, r(-1)).replay(POLICY)),
        Err(SupportDopValidationError::NegativeExpansion)
    );
    let mut inconsistent = SupportDopExpansionReport::exact(1);
    inconsistent.expanded_slabs = 1;
    assert_eq!(
        certified(inconsistent.replay(POLICY)),
        Err(SupportDopValidationError::ExpansionKindMismatch)
    );
    let mut inconsistent = SupportDopExpansionReport::exact(1);
    inconsistent.expansion = r(1);
    assert_eq!(
        certified(inconsistent.replay(POLICY)),
        Err(SupportDopValidationError::ExpansionKindMismatch)
    );
    let mut inconsistent = SupportDopExpansionReport::lossy_adapter(1);
    inconsistent.expanded_slabs = 0;
    assert_eq!(
        certified(inconsistent.replay(POLICY)),
        Err(SupportDopValidationError::ExpansionKindMismatch)
    );
}

/// Check the listed empty-input, count, axis, and witness validation failures.
///
/// Mutations cover out-of-range indices, mismatched points/distances, and
/// nonminimal/nonmaximal witnesses on a three-point x-axis fixture. Despite the
/// name, this finite mutation set is not an exhaustive forgery proof.
#[test]
fn witnessed_support_dop_rejects_every_forgeable_source_mismatch() {
    let points = [pi(0, 0, 0), pi(4, 0, 0), pi(2, 0, 0)];
    let axes = [SupportDopAxis3::new([1, 0, 0])];

    assert_eq!(
        certified(WitnessedSupportDop3::build(&[], &axes, None, POLICY)),
        Err(SupportDopValidationError::EmptyPointSet)
    );
    assert_eq!(
        certified(WitnessedSupportDop3::build(&points, &[], None, POLICY)),
        Err(SupportDopValidationError::EmptyAxisSet)
    );
    assert_eq!(
        certified(WitnessedSupportDop3::build(
            &points,
            &axes,
            Some(SupportDopExpansionReport::exact(2)),
            POLICY
        )),
        Err(SupportDopValidationError::ExpansionAxisCountMismatch)
    );

    let dop = certified(WitnessedSupportDop3::build(&points, &axes, None, POLICY)).unwrap();
    assert_eq!(certified(dop.replay(&points, POLICY)), Ok(()));
    assert_eq!(
        certified(dop.replay(&[], POLICY)),
        Err(SupportDopValidationError::EmptyPointSet)
    );

    let mut forged = dop.clone();
    forged.slabs.clear();
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::EmptyAxisSet)
    );

    let mut forged = dop.clone();
    forged.vertex_count += 1;
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::VertexCountMismatch)
    );

    let mut forged = dop.clone();
    forged.expansion.axis_count += 1;
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::ExpansionAxisCountMismatch)
    );

    let mut forged = dop.clone();
    forged.slabs[0].axis = SupportDopAxis3::new([0, 0, 0]);
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::ZeroAxis)
    );

    let mut forged = dop.clone();
    forged.slabs[0].min.vertex = points.len();
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::WitnessOutOfRange)
    );

    let mut forged = dop.clone();
    forged.slabs[0].min.point = pi(99, 0, 0);
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::WitnessPointMismatch)
    );

    let mut forged = dop.clone();
    forged.slabs[0].min.distance = r(1);
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::WitnessDistanceMismatch)
    );

    let mut forged = dop.clone();
    forged.slabs[0].min = forged.slabs[0].max.clone();
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::WitnessNotMinimal)
    );

    let mut forged = dop;
    forged.slabs[0].max.vertex = 2;
    forged.slabs[0].max.point = points[2].clone();
    forged.slabs[0].max.distance = r(2);
    assert_eq!(
        certified(forged.replay(&points, POLICY)),
        Err(SupportDopValidationError::WitnessNotMaximal)
    );
}

/// Check refresh counters and selected witnesses after four single-vertex changes.
///
/// A nonwitness extends either extreme or stays internal; changing the existing
/// maximum witness triggers rebuild. Invalid changed indices, vertex counts, and
/// expansion axis counts fail. Counter assertions do not measure runtime cost.
#[test]
fn witnessed_support_dop_refresh_distinguishes_rebuild_extension_and_noop() {
    let initial = [pi(0, 0, 0), pi(4, 0, 0), pi(2, 0, 0)];
    let axes = [SupportDopAxis3::new([1, 0, 0])];

    let mut dop = certified(WitnessedSupportDop3::build(&initial, &axes, None, POLICY)).unwrap();
    let mut points = initial.clone();
    points[2] = pi(6, 0, 0);
    let report = certified(dop.refresh(&points, &[2], POLICY)).unwrap();
    assert_eq!(report.axes_extended, 1);
    assert_eq!(report.axes_rebuilt, 0);
    assert_eq!(report.axes_unchanged, 0);
    assert_eq!(report.invalidated_witness_axes, 0);
    assert_eq!(dop.slabs[0].max.vertex, 2);

    let mut dop = certified(WitnessedSupportDop3::build(&initial, &axes, None, POLICY)).unwrap();
    let mut points = initial.clone();
    points[2] = pi(-1, 0, 0);
    let report = certified(dop.refresh(&points, &[2], POLICY)).unwrap();
    assert_eq!(report.axes_extended, 1);
    assert_eq!(dop.slabs[0].min.vertex, 2);

    let mut dop = certified(WitnessedSupportDop3::build(&initial, &axes, None, POLICY)).unwrap();
    let mut points = initial.clone();
    points[2] = pi(3, 0, 0);
    let report = certified(dop.refresh(&points, &[2], POLICY)).unwrap();
    assert_eq!(report.axes_unchanged, 1);

    let mut dop = certified(WitnessedSupportDop3::build(&initial, &axes, None, POLICY)).unwrap();
    let mut points = initial.clone();
    points[1] = pi(5, 0, 0);
    let report = certified(dop.refresh(&points, &[1], POLICY)).unwrap();
    assert_eq!(report.axes_rebuilt, 1);
    assert_eq!(report.invalidated_witness_axes, 1);

    assert_eq!(
        certified(dop.refresh(&points, &[points.len()], POLICY)),
        Err(SupportDopValidationError::ChangedVertexOutOfRange)
    );
    assert_eq!(
        certified(dop.refresh(&points[..2], &[], POLICY)),
        Err(SupportDopValidationError::VertexCountMismatch)
    );
    dop.expansion.axis_count += 1;
    assert_eq!(
        certified(dop.refresh(&points, &[], POLICY)),
        Err(SupportDopValidationError::ExpansionAxisCountMismatch)
    );
}

/// Check empty-input behavior and the listed retained AABB-report validation failures.
///
/// Mutations exercise slab indices/bounds, missing or inverted projected intervals,
/// relations, terminal markers, and invalid-slab evidence. A changed query must
/// fail source replay. Empty construction checks also retain source-point counts;
/// the finite cases do not cover every malformed report.
#[test]
fn support_dop_aabb_report_validation_rejects_each_retained_evidence_forge() {
    let empty = SupportDop3::from_slabs(Vec::new());
    let empty_report = certified(empty.classify_aabb3_report(&pi(0, 0, 0), &pi(1, 1, 1), POLICY));
    assert_eq!(certified(empty_report.replay(None, POLICY)), Ok(()));
    assert_eq!(
        empty.classify_point(&pi(0, 0, 0), POLICY).value(),
        Some(ConvexPointLocation::Degenerate)
    );
    let mut forged = empty_report;
    forged.relation = SupportDopRelation::ConservativeOverlap;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::EmptyDopRelationMismatch)
    );

    let empty_from_axes = certified(SupportDop3::from_points(&[], &[pi(0, 0, 0)], POLICY));
    assert!(empty_from_axes.slabs().is_empty());
    assert_eq!(empty_from_axes.source_point_count(), 1);
    let empty_from_points = certified(SupportDop3::from_points(&[pi(1, 0, 0)], &[], POLICY));
    assert!(empty_from_points.slabs().is_empty());
    assert_eq!(empty_from_points.source_point_count(), 0);

    let dop = SupportDop3::from_slabs(vec![SupportSlab3::new(pi(1, 0, 0), r(0), r(4))]);
    let min = pi(1, 0, 0);
    let max = pi(2, 1, 1);
    let report = certified(dop.classify_aabb3_report(&min, &max, POLICY));
    assert_eq!(certified(report.replay(None, POLICY)), Ok(()));

    let mut forged = report.clone();
    forged.slab_reports[0].slab_index = 1;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::SlabIndexMismatch)
    );

    let mut forged = report.clone();
    forged.slab_reports[0].slab.min = r(5);
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::SlabBoundsInvalid)
    );

    let mut forged = report.clone();
    forged.slab_reports[0].query_min = None;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::MissingQueryInterval)
    );

    let mut forged = report.clone();
    forged.slab_reports[0].query_min = Some(r(3));
    forged.slab_reports[0].query_max = Some(r(2));
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::QueryIntervalInvalid)
    );

    let mut forged = report.clone();
    forged.slab_reports[0].relation = SupportDopRelation::BoundaryTouch;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::SlabRelationMismatch)
    );

    let mut forged = report.clone();
    forged.terminal_slab = Some(0);
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::TerminalSlabMismatch)
    );

    assert_eq!(
        certified(report.replay(Some((&dop, &pi(2, 0, 0), &pi(3, 1, 1))), POLICY)),
        Err(SupportDopAabb3ValidationError::SourceReplayMismatch)
    );

    let invalid = SupportDop3::from_slabs(vec![SupportSlab3::new(pi(1, 0, 0), r(4), r(0))]);
    let invalid_report = certified(invalid.classify_aabb3_report(&min, &max, POLICY));
    let mut forged = invalid_report.clone();
    forged.slab_reports[0].query_min = Some(r(1));
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::DegenerateSlabHasQueryInterval)
    );
    let mut forged = invalid_report;
    forged.terminal_slab = None;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopAabb3ValidationError::TerminalSlabMismatch)
    );
}

/// Check selected empty, invalid, and infeasible plane-report mutations and source mismatch.
///
/// Assertions distinguish halfspace-count, carrier/side-witness, missing-carrier,
/// unexpected-side, and relation errors. The mismatched source plane must fail
/// replay. These cases do not prove complete validator soundness.
#[test]
fn support_dop_plane_report_validation_rejects_each_retained_evidence_forge() {
    let plane = Plane3::new(pi(1, 0, 0), r(-2));
    let empty = SupportDop3::from_slabs(Vec::new());
    let empty_report = certified(empty.classify_plane3_report(&plane, POLICY));
    assert_eq!(certified(empty_report.replay(None, POLICY)), Ok(()));
    let mut forged = empty_report;
    forged.relation = SupportDopPlaneRelation::Below;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::EmptyDopRelationMismatch)
    );

    let invalid = SupportDop3::from_slabs(vec![SupportSlab3::new(pi(1, 0, 0), r(2), r(1))]);
    let invalid_report = certified(invalid.classify_plane3_report(&plane, POLICY));
    assert_eq!(certified(invalid_report.replay(None, POLICY)), Ok(()));
    let mut forged = invalid_report;
    forged.relation = SupportDopPlaneRelation::Intersecting;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::SlabHalfspaceCountMismatch)
    );

    let dop = SupportDop3::from_slabs(vec![SupportSlab3::new(pi(1, 0, 0), r(0), r(1))]);
    let report = certified(dop.classify_plane3_report(&plane, POLICY));
    assert_eq!(certified(report.replay(None, POLICY)), Ok(()));

    let mut forged = report.clone();
    forged.slab_halfspaces.pop();
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::SlabHalfspaceCountMismatch)
    );

    let mut forged = report.clone();
    forged.carrier_feasibility = None;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::CarrierFeasibilityMismatch)
    );

    let mut forged = report.clone();
    forged
        .carrier_feasibility
        .as_mut()
        .expect("carrier report")
        .witness = Some(pi(99, 0, 0));
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::CarrierFeasibilityMismatch)
    );

    let mut forged = report.clone();
    forged
        .below_feasibility
        .as_mut()
        .expect("below report")
        .witness = Some(pi(99, 0, 0));
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::BelowFeasibilityMismatch)
    );

    let mut forged = report.clone();
    forged.above_feasibility = Some(HalfspaceFeasibilityReport::feasible(
        pi(99, 0, 0),
        [None; 3],
    ));
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::AboveFeasibilityMismatch)
    );

    assert_eq!(
        certified(report.replay(Some((&dop, &Plane3::new(pi(1, 0, 0), r(-3)))), POLICY)),
        Err(SupportDopPlane3ValidationError::SourceReplayMismatch)
    );

    let mut forged = report.clone();
    forged.slab_count = usize::MAX;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::SlabHalfspaceCountMismatch)
    );

    let mut forged = report.clone();
    forged.below_feasibility = Some(HalfspaceFeasibilityReport::infeasible(None));
    forged.relation = SupportDopPlaneRelation::Above;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::BelowFeasibilityMismatch)
    );

    let infeasible = SupportDop3::from_slabs(vec![
        SupportSlab3::new(pi(1, 0, 0), r(0), r(0)),
        SupportSlab3::new(pi(1, 0, 0), r(1), r(1)),
    ]);
    let infeasible_report = certified(infeasible.classify_plane3_report(&plane, POLICY));
    let mut forged = infeasible_report.clone();
    forged.below_feasibility = Some(HalfspaceFeasibilityReport::infeasible(None));
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::UnexpectedSideFeasibility)
    );
    let mut forged = infeasible_report;
    forged.relation = SupportDopPlaneRelation::Above;
    assert_eq!(
        certified(forged.replay(None, POLICY)),
        Err(SupportDopPlane3ValidationError::RelationMismatch)
    );
}

/// A later zero axis can reject a rebuild after an earlier witness has moved.
/// Restore the first slab and allow the corrected edit to run on the same carrier.
#[test]
fn refresh_restores_earlier_rebuilds_when_a_later_axis_is_invalid() {
    let inputs = [pi(0, 0, 0), pi(1, 1, 0)];
    let axes = [
        SupportDopAxis3::new([1, 0, 0]),
        SupportDopAxis3::new([0, 1, 0]),
    ];
    let mut dop = certified(WitnessedSupportDop3::build(&inputs, &axes, None, POLICY)).unwrap();
    dop.slabs[1].axis = SupportDopAxis3::new([0, 0, 0]);
    let before = dop.clone();
    let changed = [inputs[0].clone(), pi(2, 3, 0)];
    assert_eq!(
        certified(dop.refresh(&changed, &[1], POLICY)),
        Err(SupportDopValidationError::ZeroAxis)
    );
    assert_eq!(dop, before);
    dop.slabs[1].axis = axes[1];
    assert_eq!(
        certified(dop.refresh(&changed, &[1], POLICY))
            .unwrap()
            .axes_rebuilt,
        2
    );
    assert_eq!(dop.slabs[0].max.distance, r(2));
    assert_eq!(dop.slabs[1].max.distance, r(3));
}

/// A zero projection is constant. Including zero admits all space and
/// excluding it rejects every point, regardless of equality to either bound.
#[test]
fn zero_axis_cannot_create_a_point_boundary() {
    for policy in [PredicatePolicy::STRICT, POLICY] {
        for (min, max, expected) in [
            (0, 0, ConvexPointLocation::Inside),
            (-1, 0, ConvexPointLocation::Inside),
            (0, 1, ConvexPointLocation::Inside),
            (1, 2, ConvexPointLocation::Outside),
            (-2, -1, ConvexPointLocation::Outside),
            (1, 0, ConvexPointLocation::Degenerate),
        ] {
            let slabs =
                SupportDop3::from_slabs(vec![SupportSlab3::new(pi(0, 0, 0), r(min), r(max))]);
            assert_eq!(
                certified(slabs.classify_point(&pi(2, 3, 4), policy)),
                expected
            );
        }
        let axes = [pi(0, 0, 0), pi(1, 0, 0)];
        let points = [pi(0, 0, 0), pi(4, 0, 0)];
        let built = certified(SupportDop3::from_points(&axes, &points, policy));
        for (x, expected) in [
            (2, ConvexPointLocation::Inside),
            (0, ConvexPointLocation::Boundary),
            (5, ConvexPointLocation::Outside),
        ] {
            assert_eq!(
                certified(built.classify_point(&pi(x, 0, 0), policy)),
                expected
            );
        }
    }
}
