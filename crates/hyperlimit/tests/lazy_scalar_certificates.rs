//! Serde scalar-certificate fixtures consumed by sign, ordering and orientation queries.
//!
//! Named constants reload in this process after removing any computable payload.
//! Lazy decimal powers retain their full defining graphs. Their comparisons
//! and triangle orientations must carry exact receipts under both policies.

#![cfg(feature = "serde")]

use hyperlimit::{Point2, PredicatePolicy, Sign, classify_real_sign, orient2};
use hyperreal::Real;

/// Sign and orientation fixtures must produce certified decisions.
#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

/// Reload pi, sqrt(2), and ln(3) after removing the optional computable member.
///
/// Confirm the field was removed, then compare each reconstructed
/// scalar with its source. Its sign must be positive and the orientation
/// of (0, 0), (1, 0), (0, value) must change sign on reversal.
/// Both policies must certify all four decisions.
#[test]
fn lazy_scalar_certificates_reach_strict_geometric_predicates() {
    for source in [
        Real::pi(),
        Real::from(2).sqrt().unwrap(),
        Real::from(3).ln().unwrap(),
    ] {
        let mut wire = serde_json::to_value(&source).unwrap();
        assert!(wire.as_object_mut().unwrap().remove("computable").is_some());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let value = Real::from_json(&wire.to_string()).unwrap();
            assert_eq!(
                certified(hyperlimit::compare_reals(&value, &source, policy)),
                std::cmp::Ordering::Equal
            );
            assert_eq!(
                certified(classify_real_sign(&value, policy)),
                Sign::Positive
            );
            let a = Point2::new(Real::zero(), Real::zero());
            let b = Point2::new(Real::one(), Real::zero());
            let c = Point2::new(Real::zero(), value);
            assert_eq!(certified(orient2(&a, &b, &c, policy)), Sign::Positive);
            assert_eq!(certified(orient2(&a, &c, &b, policy)), Sign::Negative);
        }
    }
}

/// The horizontal coordinates are 9 and 10 in units of 10^-2000001.
/// The third vertex sits one unit directly above the first.
/// The signed area determinant follows from the order of the restored endpoints.
#[test]
fn restored_scientific_endpoints_give_certified_triangle_orientation() {
    use hyperlimit::{Certainty, Escalation, PredicateOutcome, compare_reals};
    use std::cmp::Ordering;

    let lower: Real = "9e-2000001".parse().unwrap();
    let upper: Real = "1e-2000000".parse().unwrap();
    let left = Point2::new(Real::from_bytes(&lower.to_bytes()).unwrap(), Real::zero());
    let right = Point2::new(Real::from_json(&upper.to_json()).unwrap(), Real::zero());
    let top = Point2::new(left.x.clone(), Real::one());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            compare_reals(&left.x, &right.x, policy),
            PredicateOutcome::decided(Ordering::Less, Certainty::Exact, Escalation::Structural)
        );
        for (a, b, expected) in [
            (&left, &right, Sign::Positive),
            (&right, &left, Sign::Negative),
        ] {
            assert!(matches!(orient2(a, b, &top, policy),
                PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. } if value == expected));
        }
    }
}
