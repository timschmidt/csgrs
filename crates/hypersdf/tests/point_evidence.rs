//! Successful scalar comparisons remain part of each consuming point report.
use hyperlimit::{Certainty, Escalation, Point3};
use hyperreal::Real;
use hypersdf::{Sdf, SdfEvidenceStatus, SdfExpr, SdfPointLocation};

/// Embed a retained x coordinate in the horizontal axis.
fn point(x: Real) -> Point3 {
    Point3::new(x, 0.into(), 0.into())
}

/// Receipt of the strict branch e < π, established by certified refinement.
const REFINED: SdfEvidenceStatus = SdfEvidenceStatus::Certified {
    certainty: Certainty::Exact,
    stage: Escalation::Refined,
};

/// Both constants have a positive sign. The returned minimum still requires
/// comparing their values. Subtracting e makes the terminal sign trivial.
#[test]
fn scalar_branch_survives_csg_and_offset_classification() {
    let origin = point(0.into());
    let min = SdfExpr::constant(Real::pi()).union(SdfExpr::constant(Real::e()));
    let zero = Sdf::new(min.clone().offset(Real::e())).classify_point(&origin);
    assert_eq!(zero.scalar_value, Some(Real::zero()));
    assert_eq!(zero.location, SdfPointLocation::Boundary);
    assert_eq!(zero.evidence, REFINED);
    let positive = Sdf::new(min).classify_point(&origin);
    assert_eq!(positive.scalar_value, Some(Real::e()));
    assert_eq!(positive.evidence, REFINED);
}

/// The endpoint of this degenerate core is on its boundary. Querying the
/// primitive directly and through its field both consume the refined axis order.
#[test]
fn rounded_box_sign_keeps_its_core_order() {
    let a = point(Real::e());
    let expr = SdfExpr::rounded_aabb(point(Real::pi()), a.clone(), 0.into());
    let SdfExpr::Primitive(primitive) = &expr else {
        unreachable!()
    };
    assert_eq!(
        SdfEvidenceStatus::from_outcome(&primitive.classify_point(&a)),
        REFINED
    );
    let report = Sdf::new(expr).classify_point(&a);
    assert_eq!(report.scalar_value, Some(Real::zero()));
    assert_eq!(report.location, SdfPointLocation::Boundary);
    assert_eq!(report.evidence, REFINED);
}

/// Only the inactive child requires comparing e and π. Its zero value
/// selects the coordinate field at x=-1, giving the exact x unit gradient.
#[test]
fn differential_keeps_scalar_evidence_from_the_inactive_branch() {
    let inactive = SdfExpr::constant(Real::e())
        .union(SdfExpr::constant(Real::pi()))
        .offset(Real::e());
    let field = Sdf::new(SdfExpr::x().union(inactive));
    let at = point((-1).into());
    let gradient = field.gradient_point(&at);
    assert_eq!(
        gradient.gradient,
        Some(hyperlattice::Vector3([1.into(), 0.into(), 0.into()]))
    );
    assert_eq!(gradient.evidence, REFINED);
    assert_eq!(field.normal_point(&at).evidence, REFINED);
}

/// Each absorbing sign suffices in either operand position when the sibling's
/// scalar is invalid. Negation reverses the sign and preserves its receipt.
#[test]
fn decisive_csg_locations_survive_absent_scalars() {
    let origin = point(0.into());
    let invalid = SdfExpr::sphere(origin.clone(), (-1).into());
    let inside = SdfExpr::constant((-1).into());
    let outside = SdfExpr::constant(1.into());
    for expr in [
        invalid.clone().union(inside.clone()),
        inside.union(invalid.clone()),
        outside.clone().intersection(invalid.clone()).complement(),
        invalid.intersection(outside).complement(),
    ] {
        let report = Sdf::new(expr).classify_point(&origin);
        assert_eq!(report.location, SdfPointLocation::Inside);
        assert!(matches!(
            report.evidence,
            SdfEvidenceStatus::Certified { .. }
        ));
        assert_eq!(report.scalar_value, None);
    }
}
