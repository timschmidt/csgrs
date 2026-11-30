//! Exact contact materials and first contact-query reports.
//!
//! Runtime engines usually build contact manifolds with margins, tolerances,
//! and iterative solvers. This module keeps the first contact boundary exact:
//! material coefficients are validated as exact values and AABB/AABB contact
//! state is classified as separated, touching, or intersecting without an
//! epsilon. Approximate manifold proposals may be useful, but accepted
//! topological contact decisions need exact or certified replay.
//!
//! The report surface is intentionally pre-solver. Complementarity and impulse
//! policies are named in the integration module, while this module only
//! provides the exact geometric and material facts those solvers consume.

use hyperlattice::Vector3;
use hyperlimit::{Aabb3Intersection, PredicateOutcome};
use hyperreal::{Real, RealSign};

use crate::{AxisAlignedBox3, PhysicsError, PhysicsResult};

/// Exact contact material coefficients.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactMaterial {
    /// Provenance label or material handle.
    pub source: String,
    /// Coulomb friction coefficient.
    pub friction: Real,
    /// Normal restitution coefficient in `[0, 1]`.
    pub restitution: Real,
}

/// Contact classification for two exact shapes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ContactClassification {
    /// Certified strict separation.
    Separated,
    /// Certified boundary contact without volume overlap.
    Touching,
    /// Certified overlap/intersection.
    Intersecting,
    /// Query could not certify a decision.
    Unknown,
}

/// Exact AABB/AABB contact report.
#[derive(Clone, Debug, PartialEq)]
pub struct AabbContactReport3 {
    /// Contact classification.
    pub classification: ContactClassification,
    /// For boxes that meet, the smaller of the two translations along each axis
    /// that align opposing faces. For a contained box this can exceed the length
    /// of the common interval. A separated pair stores three zeros.
    pub overlaps: [Real; 3],
    /// First axis in XYZ order attaining the minimum penetration for positive-volume intersection.
    pub minimum_overlap_axis: Option<usize>,
}

impl ContactMaterial {
    /// Creates a contact material after validating coefficient domains.
    pub fn new(
        source: impl Into<String>,
        friction: Real,
        restitution: Real,
    ) -> PhysicsResult<Self> {
        require_nonnegative(&friction, PhysicsError::NegativeFrictionCoefficient)?;
        require_fraction(&restitution)?;
        Ok(Self {
            source: source.into(),
            friction,
            restitution,
        })
    }
}

impl AabbContactReport3 {
    /// Classify the current closed boxes under strict predicates. Both corner
    /// pairs must be componentwise ordered. Reversed bounds and undecided
    /// comparisons propagate as distinct physics errors. A collapsed axis is
    /// permitted and an intersection of zero volume is touching.
    pub fn classify(left: &AxisAlignedBox3, right: &AxisAlignedBox3) -> PhysicsResult<Self> {
        left.validate_bounds()?;
        right.validate_bounds()?;
        let mut overlaps = [Real::zero(), Real::zero(), Real::zero()];
        let relation = decide(hyperlimit::classify_aabb3_intersection(
            &point3_from_vector(&left.min),
            &point3_from_vector(&left.max),
            &point3_from_vector(&right.min),
            &point3_from_vector(&right.max),
            crate::STRICT_PREDICATE_POLICY,
        ))?;

        if relation == Aabb3Intersection::Disjoint {
            return Ok(Self {
                classification: ContactClassification::Separated,
                overlaps,
                minimum_overlap_axis: None,
            });
        }
        for (axis, overlap) in overlaps.iter_mut().enumerate() {
            let left_before_right = left.max[axis].clone() - right.min[axis].clone();
            let right_before_left = right.max[axis].clone() - left.min[axis].clone();
            *overlap = min_real(left_before_right, right_before_left)?;
        }

        if relation == Aabb3Intersection::Touching {
            Ok(Self {
                classification: ContactClassification::Touching,
                overlaps,
                minimum_overlap_axis: None,
            })
        } else {
            Ok(Self {
                minimum_overlap_axis: minimum_overlap_axis(&overlaps)?,
                classification: ContactClassification::Intersecting,
                overlaps,
            })
        }
    }
}

/// Select the first least penetration in XYZ order by strict comparisons, propagating uncertainty.
fn minimum_overlap_axis(overlaps: &[Real; 3]) -> PhysicsResult<Option<usize>> {
    let mut best = 0_usize;
    for axis in 1..3 {
        if less(&overlaps[axis], &overlaps[best])? {
            best = axis;
        }
    }
    Ok(Some(best))
}

/// Choose the smaller operand under strict ordering, keeping the right operand on equality.
fn min_real(left: Real, right: Real) -> PhysicsResult<Real> {
    if less(&left, &right)? {
        Ok(left)
    } else {
        Ok(right)
    }
}

/// Reject a proved negative coefficient with the caller’s error and propagate an undecided sign.
fn require_nonnegative(value: &Real, error: PhysicsError) -> PhysicsResult<()> {
    match sign(value)? {
        RealSign::Positive | RealSign::Zero => Ok(()),
        RealSign::Negative => Err(error),
    }
}

/// Require a restitution coefficient between zero and one inclusive using strict comparisons.
fn require_fraction(value: &Real) -> PhysicsResult<()> {
    let lower = sign(value)?;
    let upper = compare(value, &Real::one())?;
    match (lower, upper) {
        (
            RealSign::Positive | RealSign::Zero,
            core::cmp::Ordering::Less | core::cmp::Ordering::Equal,
        ) => Ok(()),
        _ => Err(PhysicsError::InvalidRestitutionCoefficient),
    }
}

/// Decide strict inequality or propagate an unknown shape query.
fn less(left: &Real, right: &Real) -> PhysicsResult<bool> {
    Ok(compare(left, right)? == core::cmp::Ordering::Less)
}

/// Classify the scalar by its strict ordering against zero.
fn sign(value: &Real) -> PhysicsResult<RealSign> {
    match compare(value, &Real::zero())? {
        core::cmp::Ordering::Less => Ok(RealSign::Negative),
        core::cmp::Ordering::Equal => Ok(RealSign::Zero),
        core::cmp::Ordering::Greater => Ok(RealSign::Positive),
    }
}

/// Extract a strict scalar comparison, translating an unresolved decision to the physics error.
fn compare(left: &Real, right: &Real) -> PhysicsResult<core::cmp::Ordering> {
    hyperlimit::compare_reals(left, right, crate::STRICT_PREDICATE_POLICY)
        .value()
        .ok_or(PhysicsError::UnknownShapeQuery)
}

/// Extract the value of a strict shape predicate or return an unknown shape query.
fn decide<T>(outcome: PredicateOutcome<T>) -> PhysicsResult<T> {
    outcome.value().ok_or(PhysicsError::UnknownShapeQuery)
}

/// Copy the three exact coordinate handles into the predicate layer’s point carrier.
fn point3_from_vector(vector: &Vector3) -> hyperlimit::Point3 {
    hyperlimit::Point3::new(vector[0].clone(), vector[1].clone(), vector[2].clone())
}
