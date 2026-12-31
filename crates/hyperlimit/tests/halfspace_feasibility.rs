//! Certified active-set and Farkas replay controls for `n . x + d <= 0`.
//!
//! Rational fixtures check selected witnesses, indices, contradiction data
//! and replay after mutation. A symbolic offset separates the cost of
//! rejecting a candidate from the cost of replaying the final report.

#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

use hyperlimit::{
    HalfspaceFeasibility, HalfspaceFeasibilityReport, HalfspaceInfeasibilityCertificate, Plane3,
    Point3, PredicateOutcome, classify_halfspace_feasibility3,
};
use hyperreal::{Rational, Real};

/// Approximation-permitted policy for controls that must still certify.
const APPROX: hyperlimit::PredicatePolicy = hyperlimit::PredicatePolicy::APPROXIMATE_512;

/// Convert an integer fixture value exactly to Real.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Construct a rational fixture value, requiring a nonzero denominator.
fn q(num: i64, den: u64) -> Real {
    Real::from(Rational::fraction(num, den).expect("test denominator is nonzero"))
}

/// Construct a point from three supplied Real coordinates.
fn p(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Construct an exact integer-coordinate point; the name does not denote the pi constant.
fn pi(x: i64, y: i64, z: i64) -> Point3 {
    p(r(x), r(y), r(z))
}

/// Construct an integer-coefficient closed inequality `n . x + offset <= 0`.
fn plane(nx: i64, ny: i64, nz: i64, offset: i64) -> Plane3 {
    Plane3::new(pi(nx, ny, nz), r(offset))
}

/// Check origin acceptance and replay for the box from zero to four on every axis.
#[test]
fn halfspace_feasibility_accepts_origin_for_side_four_box() {
    let planes = vec![
        plane(-1, 0, 0, 0),
        plane(1, 0, 0, -4),
        plane(0, -1, 0, 0),
        plane(0, 1, 0, -4),
        plane(0, 0, -1, 0),
        plane(0, 0, 1, -4),
    ];

    let report = certified(classify_halfspace_feasibility3(&planes, APPROX));

    assert_eq!(report.status, HalfspaceFeasibility::Feasible);
    assert_eq!(report.witness, Some(pi(0, 0, 0)));
    assert_eq!(report.active_planes, [None, None, None]);
    assert!(certified(report.validate_against_planes(&planes, APPROX)));
}

/// Check the slab `2 <= x <= 5` returns `(2,0,0)`, the first active index, and valid replay.
#[test]
fn halfspace_feasibility_finds_single_plane_projection_when_origin_fails() {
    let planes = vec![plane(-1, 0, 0, 2), plane(1, 0, 0, -5)];

    let report = certified(classify_halfspace_feasibility3(&planes, APPROX));

    assert_eq!(report.status, HalfspaceFeasibility::Feasible);
    assert_eq!(report.witness, Some(pi(2, 0, 0)));
    assert_eq!(report.active_planes[0], Some(0));
    assert!(certified(report.validate_against_planes(&planes, APPROX)));
}

/// Check two lower bounds yield `(2,3,0)` with the first two active indices.
#[test]
fn halfspace_feasibility_finds_line_projection_for_two_active_planes() {
    let planes = vec![
        plane(-1, 0, 0, 2),
        plane(0, -1, 0, 3),
        plane(1, 0, 0, -5),
        plane(0, 1, 0, -6),
    ];

    let report = certified(classify_halfspace_feasibility3(&planes, APPROX));

    assert_eq!(report.status, HalfspaceFeasibility::Feasible);
    assert_eq!(report.witness, Some(pi(2, 3, 0)));
    assert_eq!(report.active_planes, [Some(0), Some(1), None]);
    assert!(certified(report.validate_against_planes(&planes, APPROX)));
}

/// Require the rational witness `(1/2,1/3,1/5)` and all three lower-bound indices.
#[test]
fn halfspace_feasibility_finds_exact_rational_vertex() {
    let planes = vec![
        Plane3::new(p(r(-2), r(0), r(0)), r(1)),
        Plane3::new(p(r(0), r(-3), r(0)), r(1)),
        Plane3::new(p(r(0), r(0), r(-5)), r(1)),
        plane(1, 0, 0, -1),
        plane(0, 1, 0, -1),
        plane(0, 0, 1, -1),
    ];

    let report = certified(classify_halfspace_feasibility3(&planes, APPROX));

    assert_eq!(report.status, HalfspaceFeasibility::Feasible);
    assert_eq!(report.witness, Some(p(q(1, 2), q(1, 3), q(1, 5))));
    assert_eq!(report.active_planes, [Some(0), Some(1), Some(2)]);
    assert!(certified(report.validate_against_planes(&planes, APPROX)));
}

/// Check opposed slabs produce two-plane contradiction data with offset sum one and replay.
#[test]
fn halfspace_feasibility_rejects_inconsistent_parallel_slabs() {
    let planes = vec![plane(1, 0, 0, 1), plane(-1, 0, 0, 0)];

    let report = certified(classify_halfspace_feasibility3(&planes, APPROX));

    assert_eq!(report.status, HalfspaceFeasibility::Infeasible);
    assert!(report.witness.is_none());
    let certificate = report
        .infeasibility_certificate
        .as_ref()
        .expect("opposed slabs should produce a two-plane Farkas certificate");
    assert_eq!(certificate.active_planes, [Some(0), Some(1), None, None]);
    assert_eq!(certificate.offset_sum, r(1));
    assert!(certified(report.validate_against_planes(&planes, APPROX)));
}

/// Check `0 . x + 1 <= 0` produces a one-plane certificate with offset sum one and replay.
#[test]
fn halfspace_feasibility_rejects_zero_normal_positive_offset() {
    let planes = vec![plane(0, 0, 0, 1)];

    let report = certified(classify_halfspace_feasibility3(&planes, APPROX));

    assert_eq!(report.status, HalfspaceFeasibility::Infeasible);
    assert!(report.witness.is_none());
    let certificate = report
        .infeasibility_certificate
        .as_ref()
        .expect("zero-normal contradiction should produce a one-plane Farkas certificate");
    assert_eq!(certificate.active_planes, [Some(0), None, None, None]);
    assert_eq!(certificate.offset_sum, r(1));
    assert!(certified(
        certificate.validate_against_planes(&planes, APPROX)
    ));
}

/// Check incompatible tetrahedral bounds yield four selected planes, offset sum one, and replay.
#[test]
fn halfspace_feasibility_reports_four_plane_farkas_certificate() {
    let planes = vec![
        plane(-1, 0, 0, 1),
        plane(0, -1, 0, 1),
        plane(0, 0, -1, 1),
        plane(1, 1, 1, -2),
    ];

    let report = certified(classify_halfspace_feasibility3(&planes, APPROX));

    assert_eq!(report.status, HalfspaceFeasibility::Infeasible);
    let certificate = report
        .infeasibility_certificate
        .as_ref()
        .expect("tetrahedral infeasibility should produce a four-plane Farkas certificate");
    assert_eq!(
        certificate.active_planes,
        [Some(0), Some(1), Some(2), Some(3)]
    );
    assert_eq!(certificate.offset_sum, r(1));
    assert!(certified(
        certificate.validate_against_planes(&planes, APPROX)
    ));
}

/// A witness must satisfy its active planes. A report without a contradiction
/// certificate must replay the feasibility decision on the supplied system.
#[test]
fn halfspace_report_constructors_and_shape_validation_are_total() {
    let planes = [plane(1, 0, 0, 0)];
    let feasible = HalfspaceFeasibilityReport::feasible(pi(0, 0, 0), [Some(0), None, None]);
    assert!(feasible.is_feasible());
    assert!(certified(feasible.validate_against_planes(&planes, APPROX)));

    let infeasible = HalfspaceFeasibilityReport::infeasible(None);
    assert!(!infeasible.is_feasible());
    assert!(!certified(
        infeasible.validate_against_planes(&planes, APPROX)
    ));
    let impossible = [plane(1, 0, 0, 1), plane(-1, 0, 0, 0)];
    assert!(certified(
        infeasible.validate_against_planes(&impossible, APPROX)
    ));
    for active in [[Some(1), None, None], [Some(0), Some(0), None]] {
        let mut forged = feasible.clone();
        forged.active_planes = active;
        assert!(!certified(forged.validate_against_planes(&planes, APPROX)));
    }
    let mut interior = feasible.clone();
    interior.witness = Some(pi(-1, 0, 0));
    assert!(!certified(
        interior.validate_against_planes(&planes, APPROX)
    ));
    let mut mixed = feasible.clone();
    mixed.infeasibility_certificate =
        certified(classify_halfspace_feasibility3(&impossible, APPROX)).infeasibility_certificate;
    assert!(mixed.infeasibility_certificate.is_some());
    assert!(!certified(mixed.validate_against_planes(&planes, APPROX)));
    let mut mixed = infeasible;
    mixed.active_planes[0] = Some(0);
    assert!(!certified(
        mixed.validate_against_planes(&impossible, APPROX)
    ));

    let malformed_feasible = HalfspaceFeasibilityReport {
        status: HalfspaceFeasibility::Feasible,
        witness: None,
        infeasibility_certificate: None,
        active_planes: [None; 3],
    };
    assert!(!certified(
        malformed_feasible.validate_against_planes(&planes, APPROX)
    ));

    let malformed_infeasible = HalfspaceFeasibilityReport {
        status: HalfspaceFeasibility::Infeasible,
        witness: Some(pi(0, 0, 0)),
        infeasibility_certificate: None,
        active_planes: [None; 3],
    };
    assert!(!certified(
        malformed_infeasible.validate_against_planes(&planes, APPROX)
    ));
}

/// Check a valid constant contradiction and selected forged replay components.
///
/// Mutations cover negative/missing/all-zero multipliers, invalid indices, stored
/// offset mismatch, nonzero normal sum, and nonpositive offset. These rational
/// boolean checks do not cover approximate receipt loss or every representation
/// of mathematically equivalent weighted sums.
#[test]
fn farkas_certificate_replay_rejects_each_invalid_proof_component() {
    let contradiction = [plane(0, 0, 0, 1)];
    let valid = HalfspaceInfeasibilityCertificate {
        active_planes: [Some(0), None, None, None],
        multipliers: [r(1), r(0), r(0), r(0)],
        offset_sum: r(1),
    };
    assert!(certified(
        valid.validate_against_planes(&contradiction, APPROX)
    ));

    let mut forged = valid.clone();
    forged.multipliers[0] = r(-1);
    assert!(!certified(
        forged.validate_against_planes(&contradiction, APPROX)
    ));

    let mut forged = valid.clone();
    forged.active_planes[0] = Some(1);
    assert!(!certified(
        forged.validate_against_planes(&contradiction, APPROX)
    ));

    let mut forged = valid.clone();
    forged.active_planes[0] = None;
    assert!(!certified(
        forged.validate_against_planes(&contradiction, APPROX)
    ));

    let mut forged = valid.clone();
    forged.multipliers = [r(0), r(0), r(0), r(0)];
    forged.offset_sum = r(0);
    assert!(!certified(
        forged.validate_against_planes(&contradiction, APPROX)
    ));

    let mut forged = valid.clone();
    forged.offset_sum = r(2);
    assert!(!certified(
        forged.validate_against_planes(&contradiction, APPROX)
    ));

    let nonzero_normal = [plane(1, 0, 0, 1)];
    assert!(!certified(
        valid.validate_against_planes(&nonzero_normal, APPROX)
    ));

    let nonpositive_offset = [plane(0, 0, 0, 0)];
    let zero_offset = HalfspaceInfeasibilityCertificate {
        offset_sum: r(0),
        ..valid
    };
    assert!(!certified(
        zero_offset.validate_against_planes(&nonpositive_offset, APPROX)
    ));
}

/// The first 50 digits after the decimal point truncate pi from below.
/// Rejecting the origin requires refinement even when later evidence is structural.
#[test]
fn halfspace_retains_refinement_of_rejected_origin() {
    for policy in [hyperlimit::PredicatePolicy::STRICT, APPROX] {
        for nx in [0, -1] {
            let lower = "3.14159265358979323846264338327950288419716939937510"
                .parse::<Real>()
                .unwrap();
            let planes = [Plane3::new(pi(nx, 0, 0), Real::pi() - lower)];
            let result = classify_halfspace_feasibility3(&planes, policy);
            assert!(
                matches!(
                    result,
                    PredicateOutcome::Decided {
                        certainty: hyperlimit::Certainty::Exact,
                        stage: hyperlimit::Escalation::Refined,
                        ..
                    }
                ),
                "{nx} {result:?}"
            );
            let report = certified(result);
            assert_eq!(report.is_feasible(), nx == -1);
            assert!(certified(report.validate_against_planes(&planes, policy)));
        }
    }
}

/// All consumed signs for 1 <= 0 are structural, including the singular
/// reciprocal and the final contradiction with multiplier one.
#[test]
fn halfspace_constant_contradiction_is_structural() {
    for policy in [hyperlimit::PredicatePolicy::STRICT, APPROX] {
        assert!(matches!(
            classify_halfspace_feasibility3(&[plane(0, 0, 0, 1)], policy),
            PredicateOutcome::Decided {
                value,
                certainty: hyperlimit::Certainty::Exact,
                stage: hyperlimit::Escalation::Structural,
            } if !value.is_feasible()
        ));
    }
}

/// Pin the full Hyperlimit dispatch for zero through three independent
/// lower bounds and each system with a contradictory upper bound.
#[cfg(feature = "dispatch-trace")]
#[test]
fn halfspace_active_set_dispatch() {
    use hyperreal::dispatch_trace as trace;
    for policy in [hyperlimit::PredicatePolicy::STRICT, APPROX] {
        trace::reset();
        trace::with_recording(|| {
            let constraints = [plane(-1, 0, 0, 1), plane(0, -1, 0, 1), plane(0, 0, -1, 1)];
            for n in 0..=3 {
                let mut planes = constraints[..n].to_vec();
                assert!(certified(classify_halfspace_feasibility3(&planes, policy)).is_feasible());
                planes.push(plane((n > 0) as i64, (n > 1) as i64, (n > 2) as i64, 1));
                assert!(!certified(classify_halfspace_feasibility3(&planes, policy)).is_feasible());
            }
        });
        let counts = trace::take_trace();
        let expected = [
            ("classify_point_plane", "fixed-real-product-sum", 64),
            ("classify_point_plane", "real-dot", 64),
            ("decide_real_sign", "known-sign", 64),
            ("halfspace_feasibility3", "active-set-search", 8),
            ("halfspace_feasibility3", "farkas-certificate", 4),
            ("real", "known-sign", 64),
            ("real_op", "add-ref", 447),
            ("real_op", "mul-ref", 828),
            ("real_op", "sub-ref", 158),
            ("resolve_real_sign", "structural-real-facts", 64),
            ("resolve_real_sign_direct", "structural-real-facts", 236),
        ];
        assert_eq!(
            counts
                .dispatch
                .iter()
                .filter(|e| e.layer == "hyperlimit")
                .count(),
            expected.len()
        );
        for (operation, path, count) in expected {
            assert_eq!(
                counts.path_count("hyperlimit", operation, path),
                count,
                "{operation}/{path}"
            );
        }
    }
}
