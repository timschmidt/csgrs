//! Winding number vectors and boolean output classification.

use crate::context::DecisionContext;
use crate::error::{HypermeshError, HypermeshResult};
use crate::predicate::classify_real;
use crate::{Classification, Point3, Real, TriangleMesh, Vector3};

/// Winding number vector: one integer per input mesh.
pub type WindingNumberVector = Vec<i32>;

/// Winding number transition vector for crossing a polygon.
pub type WindingNumberTransitionVector = Vec<i32>;

/// Front and back winding numbers for a classified polygon.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct WindingPair {
    /// Winding on the front side.
    pub w_front: WindingNumberVector,
    /// Winding on the back side.
    pub w_back: WindingNumberVector,
}

/// Boolean operation used to classify winding vectors.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BooleanOp {
    /// Set union.
    Union,
    /// Set intersection.
    Intersection,
    /// A minus all later meshes.
    Difference,
    /// Odd parity across input meshes.
    SymmetricDifference,
}

/// One node in a topologically ordered Boolean truth DAG.
///
/// Node references must name an earlier node. Operand indices address the
/// ordered mesh slice passed to [`crate::boolean()`]. An [`Self::Operation`]
/// node applies a built-in variadic operation to every input operand.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BooleanExpression {
    /// Constant false.
    False,
    /// Constant true.
    True,
    /// Whether one operand's winding number is nonzero.
    Operand(
        /// Index in the ordered input mesh slice.
        u32,
    ),
    /// Logical negation of an earlier node.
    Not(
        /// Index of the earlier node to negate.
        u32,
    ),
    /// Logical conjunction of two earlier nodes.
    And(
        /// Earlier nodes whose values must both be true.
        [u32; 2],
    ),
    /// Logical disjunction of two earlier nodes.
    Or(
        /// Earlier nodes of which at least one must be true.
        [u32; 2],
    ),
    /// Logical exclusive-or of two earlier nodes.
    Xor(
        /// Earlier nodes whose values must differ.
        [u32; 2],
    ),
    /// One built-in variadic operation over all operands.
    Operation(
        /// Built-in operation evaluated over every input winding.
        BooleanOp,
    ),
}

/// Boolean result program evaluated from one shared surface arrangement.
#[derive(Clone, Copy, Debug)]
pub enum BooleanProgram<'a> {
    /// Request one built-in variadic operation.
    Operation(
        /// Built-in truth function for the single output.
        BooleanOp,
    ),
    /// Request arbitrary DAG roots in the supplied order.
    Expressions {
        /// Topologically ordered truth nodes.
        nodes: &'a [BooleanExpression],
        /// Node indices to materialize as output results.
        roots: &'a [u32],
    },
}

impl BooleanOp {
    /// Evaluate each nonzero winding as membership in its operand. Empty
    /// input gives vacuous truth for intersection and false for the other
    /// operations. This truth function performs no mesh validation.
    #[inline]
    pub fn contains(self, winding: &[i32]) -> bool {
        match self {
            Self::Union => winding.iter().any(|value| *value != 0),
            Self::Intersection => winding.iter().all(|value| *value != 0),
            Self::Difference => {
                winding.first().copied().unwrap_or_default() != 0
                    && winding.iter().skip(1).all(|value| *value == 0)
            }
            Self::SymmetricDifference => {
                winding.iter().filter(|value| **value != 0).count() % 2 == 1
            }
        }
    }
}

/// Compare Boolean membership on the two sides of a face. Return +1 for
/// material only on the back, −1 for material only on the front, and zero
/// when the two truth values agree. Callers supply matching operand order
/// and dimensions. Each slice is evaluated independently.
pub fn classify_polygon_output(w_front: &[i32], w_back: &[i32], operation: BooleanOp) -> i8 {
    let front_in = operation.contains(w_front);
    let back_in = operation.contains(w_back);

    if !front_in && back_in {
        1
    } else if front_in && !back_in {
        -1
    } else {
        0
    }
}

/// Add `sign_direction * delta_w[i]` to each input component. A crossing
/// conventionally uses +1 or −1. Dimension mismatch and either signed
/// arithmetic overflow produce typed errors.
pub fn propagate_wnv(
    w_x: &[i32],
    sign_direction: i32,
    delta_w: &[i32],
) -> HypermeshResult<WindingNumberVector> {
    apply_transition(w_x, sign_direction, delta_w)
}

/// Copy the starting winding and apply one checked transition to that copy.
fn apply_transition(w: &[i32], sign: i32, delta_w: &[i32]) -> HypermeshResult<WindingNumberVector> {
    let mut result = w.to_vec();
    apply_transition_in_place(&mut result, sign, delta_w)?;
    Ok(result)
}

/// Verify every product and sum before storing the first updated component.
pub(crate) fn apply_transition_in_place(
    winding: &mut [i32],
    sign: i32,
    delta_w: &[i32],
) -> HypermeshResult<()> {
    if winding.len() != delta_w.len() {
        return Err(HypermeshError::WindingDimensionMismatch {
            expected: winding.len(),
            actual: delta_w.len(),
        });
    }
    for (value, delta) in winding.iter().zip(delta_w) {
        let signed_delta = sign
            .checked_mul(*delta)
            .ok_or(HypermeshError::WindingOverflow)?;
        value
            .checked_add(signed_delta)
            .ok_or(HypermeshError::WindingOverflow)?;
    }
    for (value, delta) in winding.iter_mut().zip(delta_w) {
        let signed_delta = sign
            .checked_mul(*delta)
            .expect("transition arithmetic was validated above");
        *value = value
            .checked_add(signed_delta)
            .expect("transition arithmetic was validated above");
    }
    Ok(())
}

/// Result of testing a candidate winding ray against one oriented triangle.
pub(crate) enum RayFacetRelation {
    /// The supporting line misses the triangle or its interior hit lies behind the origin.
    Miss,
    /// The determinant vanished or the line hit a boundary feature. Winding retries another ray.
    Degenerate,
    /// The ray crosses the relative interior at a positive ray parameter.
    Ahead {
        /// True when the ray points along the normal, contributing +1 to the winding sum.
        frontward: bool,
    },
    /// The relative-interior hit occurs at the ray origin.
    Origin {
        /// True when the ray points from the back of the face to the front.
        frontward: bool,
    },
}

/// Decide a candidate ray's contribution from determinant, barycentric and
/// parameter signs under the active policy. An unresolved required sign
/// propagates to the caller, which can try a fresh direction.
pub(crate) fn ray_triangle_relation(
    decisions: &DecisionContext,
    triangle: [&Point3; 3],
    origin: &Point3,
    direction: &Vector3,
) -> HypermeshResult<RayFacetRelation> {
    ray_triangle_relation_with_origin_plane(decisions, triangle, origin, direction, false)
}

/// [`ray_triangle_relation`], given whether construction already places
/// `origin` in the triangle's plane. The ray parameter of an origin in that
/// plane is zero, which would otherwise need an exact proof; the origin's
/// position relative to the edges is still decided.
pub(crate) fn ray_triangle_relation_with_origin_plane(
    decisions: &DecisionContext,
    [a, b, c]: [&Point3; 3],
    origin: &Point3,
    direction: &Vector3,
    origin_in_plane: bool,
) -> HypermeshResult<RayFacetRelation> {
    let edge_ab = b - a;
    let edge_ac = c - a;
    let cross = direction.cross(&edge_ac);
    let determinant = edge_ab.dot(&cross);
    let determinant_sign = classify_real(decisions, &determinant)?;
    if determinant_sign == Classification::On {
        return Ok(RayFacetRelation::Degenerate);
    }
    let from_a = origin - a;
    let u = from_a.dot(&cross);
    let u_sign = classify_real(decisions, &u)?;
    let cross_from_a = from_a.cross(&edge_ab);
    let v = direction.dot(&cross_from_a);
    let v_sign = classify_real(decisions, &v)?;
    let remainder = determinant.clone() - u - v;
    let remainder_sign = classify_real(decisions, &remainder)?;
    if [u_sign, v_sign, remainder_sign]
        .into_iter()
        .any(|sign| sign != Classification::On && sign != determinant_sign)
    {
        return Ok(RayFacetRelation::Miss);
    }
    if [u_sign, v_sign, remainder_sign]
        .into_iter()
        .any(|sign| sign == Classification::On)
    {
        return Ok(RayFacetRelation::Degenerate);
    }
    let frontward = determinant_sign == Classification::Negative;
    if origin_in_plane {
        return Ok(RayFacetRelation::Origin { frontward });
    }
    let ray_parameter = edge_ac.dot(&cross_from_a);
    let parameter_sign = classify_real(decisions, &ray_parameter)?;
    if parameter_sign == Classification::On {
        Ok(RayFacetRelation::Origin { frontward })
    } else if parameter_sign == determinant_sign {
        Ok(RayFacetRelation::Ahead { frontward })
    } else {
        Ok(RayFacetRelation::Miss)
    }
}

/// Winding of a validated closed PWN source away from its triangles.
///
/// Reuses exact oriented crossings without deduplicating multiplicity. A
/// complete direction supplies its own certainty; abandoned proof attempts
/// cannot qualify that independent completed proof. The finite direction count
/// is not a total-work, heap-byte or scalar-growth bound.
pub(crate) fn mesh_winding_number_decision(
    decisions: &DecisionContext,
    source: &TriangleMesh,
    point: &Point3,
    mut check_cancelled: impl FnMut() -> HypermeshResult<()>,
) -> HypermeshResult<i32> {
    // Each face-parallel or edge-hit condition excludes at most two parameters
    // on (1,t,t²): at most 4 constraints per source triangle. The caller excludes
    // source triangles from the query point. Coplanar points outside a triangle
    // cannot create a forward hit on it; parallel rays are retried.
    let candidates = source
        .triangles
        .len()
        .checked_mul(8)
        .and_then(|n| n.checked_add(1))
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "mesh winding rays",
        })?;
    let mut unresolved = None;
    'directions: for parameter in 0..candidates {
        check_cancelled()?;
        let t =
            Real::from(
                u64::try_from(parameter).map_err(|_| HypermeshError::CapacityOverflow {
                    operation: "mesh winding ray parameter",
                })?,
            );
        let direction = Vector3::from_xyz(Real::one(), t.clone(), &t * &t);
        let local = decisions.isolated();
        let mut winding = 0_i32;
        for triangle in source.triangles.iter() {
            check_cancelled()?;
            match ray_triangle_relation(
                &local,
                source.triangle_points(*triangle)?,
                point,
                &direction,
            ) {
                Ok(RayFacetRelation::Miss) => {}
                Ok(RayFacetRelation::Ahead { frontward }) => {
                    winding = winding
                        .checked_add(if frontward { 1 } else { -1 })
                        .ok_or(HypermeshError::WindingOverflow)?;
                }
                Ok(RayFacetRelation::Degenerate) => continue 'directions,
                Ok(RayFacetRelation::Origin { .. }) => {
                    return Err(HypermeshError::SurfaceArrangementFailed {
                        reason: "mesh winding query lies on a source triangle",
                    });
                }
                Err(HypermeshError::PredicateUndecided { refinement, .. }) => {
                    unresolved.get_or_insert(refinement);
                    continue 'directions;
                }
                Err(error) => return Err(error),
            }
        }
        decisions.absorb(local.certainty());
        return Ok(winding);
    }
    if let Some(refinement) = unresolved {
        Err(HypermeshError::PredicateUndecided {
            predicate: "mesh point winding",
            refinement,
        })
    } else {
        Err(HypermeshError::SurfaceArrangementFailed {
            reason: "mesh winding rays could not avoid source edges and parallel faces",
        })
    }
}

/// Regression tests for dimension checks and atomic signed arithmetic.
#[cfg(test)]
mod tests {
    use super::*;

    /// A missing operand component reports both widths.
    #[test]
    fn propagate_wnv_rejects_dimension_mismatch() {
        assert_eq!(
            propagate_wnv(&[1, 0], 1, &[1]),
            Err(HypermeshError::WindingDimensionMismatch {
                expected: 2,
                actual: 1,
            })
        );
    }

    /// Reject overflowing addition and signed multiplication independently.
    #[test]
    fn propagate_wnv_reports_checked_overflow() {
        assert_eq!(
            propagate_wnv(&[i32::MAX], 1, &[1]),
            Err(HypermeshError::WindingOverflow)
        );
        assert_eq!(
            propagate_wnv(&[0], -1, &[i32::MIN]),
            Err(HypermeshError::WindingOverflow)
        );
    }

    /// An overflow in the second component preserves the entire original row.
    #[test]
    fn in_place_transition_reports_checked_overflow_without_wrapping() {
        let mut winding = [7, i32::MAX];
        assert_eq!(
            apply_transition_in_place(&mut winding, 1, &[1, 1]),
            Err(HypermeshError::WindingOverflow)
        );
        assert_eq!(winding, [7, i32::MAX]);
    }

    /// Reverse the sign of each component before adding it to the source winding.
    #[test]
    fn propagate_wnv_applies_full_transition() {
        assert_eq!(propagate_wnv(&[1, 0], -1, &[1, -2]).unwrap(), vec![0, 2]);
    }
}
