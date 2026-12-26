//! Local attachment frames and the rigid placement that mates two of them.
//!
//! A frame is an origin, a mate axis, and an optional up vector, all
//! `hyperreal::Real` values. [`AttachmentFrame::mate`] builds the `Matrix4` that carries the
//! child frame onto the parent frame.

use hyperlattice::{Matrix4, Point3, Real, Vector3};

use super::scalar::require_direction;
use crate::Error;

/// Mechanical role of an attachment frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AttachmentRole {
    /// Fastener or mounting hole.
    Mounting,
    /// Part-to-part mate.
    Mating,
    /// Thermal contact.
    Thermal,
    /// Tool or process contact.
    Tooling,
}

/// Attachment point in a part's local coordinates.
/// Public fields permit unchecked construction/mutation. Role and handle are
/// labels. [`Self::mate`] does not check mechanical compatibility or handle identity.
#[derive(Clone, Debug, PartialEq)]
pub struct AttachmentFrame {
    /// Stable handle.
    pub handle: String,
    /// Origin of the frame.
    pub origin: Point3,
    /// Mate or insertion axis; [`Self::new`] rejects a zero or undecided axis.
    pub axis: Vector3,
    /// Roll vector. When absent, the axis selects a basis at mating time.
    pub up: Option<Vector3>,
    /// What the frame is for.
    pub role: AttachmentRole,
}

/// Constructed right-handed orthonormal frame, decomposed for its native rigid inverse.
struct RigidParts {
    /// Basis columns X, Y and normalized mate axis stored as matrix rows.
    linear: [[Real; 3]; 3],
    /// Frame origin components used in the inverse translation.
    translation: [Real; 3],
    /// Combined local-frame-to-part affine matrix.
    matrix: Matrix4,
}

impl AttachmentFrame {
    /// Store the frame after strict classification of the squared axis length.
    ///
    /// A zero axis returns [`Error::ZeroParameter`]. An undecided sign or
    /// unavailable predicate storage retains the corresponding predicate
    /// error. Construction leaves the axis unnormalized and stores the
    /// origin, up vector and labels as supplied. [`Self::mate`] builds the
    /// basis from the current fields each time.
    pub fn new(
        handle: impl Into<String>,
        origin: Point3,
        axis: Vector3,
        up: Option<Vector3>,
        role: AttachmentRole,
    ) -> Result<Self, Error> {
        require_direction(&axis, "attachment axis")?;
        Ok(Self {
            handle: handle.into(),
            origin,
            axis,
            up,
            role,
        })
    }

    /// Return the rigid placement of this child frame on `parent`.
    ///
    /// The transform maps the child origin onto the parent origin and
    /// aligns normalized axis directions without scaling. A supplied up
    /// vector selects the positive Y direction after orthogonal projection.
    /// Each omitted up vector selects a basis independently through
    /// [`Vector3::orthonormal_basis_checked`]. Supply both to specify roll.
    ///
    /// Builds the child basis first. A proved zero projection, including
    /// a parallel up vector, returns [`Error::ZeroParameter`]. Strict
    /// predicate refusals and scalar errors propagate. In particular,
    /// mutating an axis to zero can produce [`Error::Scalar`] during
    /// normalization. No mechanical role or handle checks are performed.
    pub fn mate(&self, parent: &Self) -> Result<Matrix4, Error> {
        let child_rigid = rigid_parts(self)?;
        let parent_rigid = rigid_parts(parent)?;
        // rigid_parts normalizes Z and builds orthonormal X and Y. Only
        // with that invariant do the three dot products invert the frame.
        let child_inverse =
            Matrix4::frame_dot_products(child_rigid.linear, child_rigid.translation);
        Ok(&parent_rigid.matrix * &child_inverse)
    }
}

/// Normalizes the mate axis and constructs a right-handed basis plus origin translation.
/// With explicit up, rejects its axis component, uses the unit remainder as Y,
/// and forms X as `Y × axis`. Otherwise delegates basis selection
/// to Hyperlattice. Scalar and strict projection errors stop construction
/// before the caller can compose the frame or its inverse.
fn rigid_parts(frame: &AttachmentFrame) -> Result<RigidParts, Error> {
    let axis = frame.axis.normalize_checked()?;
    let (x_axis, y_axis) = match &frame.up {
        Some(up) => {
            let rejected = reject_component(up, &axis);
            require_direction(&rejected, "projected attachment up vector")?;
            let y_axis = rejected.normalize_checked()?;
            let x_axis = y_axis.cross(&axis).normalize_checked()?;
            (x_axis, y_axis)
        },
        None => frame.axis.orthonormal_basis_checked()?,
    };
    let linear = [
        [x_axis.0[0].clone(), y_axis.0[0].clone(), axis.0[0].clone()],
        [x_axis.0[1].clone(), y_axis.0[1].clone(), axis.0[1].clone()],
        [x_axis.0[2].clone(), y_axis.0[2].clone(), axis.0[2].clone()],
    ];
    let translation = [
        frame.origin.x.clone(),
        frame.origin.y.clone(),
        frame.origin.z.clone(),
    ];
    let matrix = Matrix4::from_affine(linear.clone(), translation.clone());
    Ok(RigidParts {
        linear,
        translation,
        matrix,
    })
}

/// Removes `(vector · unit_axis) * unit_axis`; callers must supply a unit axis.
/// Keeps native scalar expressions and performs no normalization or predicate decision.
fn reject_component(vector: &Vector3, unit_axis: &Vector3) -> Vector3 {
    let scale = vector.dot(unit_axis);
    Vector3::new([
        vector.0[0].clone() - unit_axis.0[0].clone() * scale.clone(),
        vector.0[1].clone() - unit_axis.0[1].clone() * scale.clone(),
        vector.0[2].clone() - unit_axis.0[2].clone() * scale,
    ])
}

/// Exact small-coordinate witnesses for axis admission and rigid mating direction/origin.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::parts::scalar::{real_eq, vector_is_zero};

    /// Constructs an exact integer vector fixture without normalization.
    fn axis(x: i64, y: i64, z: i64) -> Vector3 {
        Vector3::new([Real::from(x), Real::from(y), Real::from(z)])
    }

    /// Constructs an exact integer point fixture.
    fn point(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    /// Requires an exactly zero mate axis to fail frame construction.
    #[test]
    fn zero_axis_is_rejected() {
        assert_eq!(
            AttachmentFrame::new(
                "hole",
                Point3::origin(),
                axis(0, 0, 0),
                None,
                AttachmentRole::Mounting,
            ),
            Err(Error::ZeroParameter {
                name: "attachment axis"
            })
        );
    }

    /// Unequal axis lengths and oblique up vectors must still yield a
    /// rigid map. Remove the axial components before measuring roll.
    /// Editing the child to make its up parallel must invalidate the mate.
    #[test]
    fn mate_uses_orthonormal_axes_for_local_coordinates() {
        let mut child = AttachmentFrame::new(
            "child",
            point(1, 2, 3),
            axis(0, 0, 2),
            Some(axis(0, 3, 4)),
            AttachmentRole::Mating,
        )
        .unwrap();
        let parent = AttachmentFrame::new(
            "parent",
            point(5, 7, 11),
            axis(0, 5, 0),
            Some(axis(0, -2, 4)),
            AttachmentRole::Mating,
        )
        .unwrap();
        let placement = child.mate(&parent).unwrap();
        assert_eq!(
            placement,
            Matrix4::new(
                [[-1, 0, 0, 6], [0, 0, 1, 4], [0, 1, 0, 9], [0, 0, 0, 1],]
                    .map(|row| row.map(Real::from))
            )
        );
        assert_eq!(parent.mate(&child).unwrap() * placement, Matrix4::identity());

        child.up = Some(axis(0, 0, -3));
        assert_eq!(
            child.mate(&parent),
            Err(Error::ZeroParameter {
                name: "projected attachment up vector"
            })
        );
    }

    /// Strictly checks the mapped origin, parallel axes and positive direction for one fallback-basis mate.
    /// Does not exercise explicit up vectors, unequal axis magnitudes or general source compatibility.
    #[test]
    fn mate_matches_origin_and_axis() {
        let child = AttachmentFrame::new(
            "child",
            point(1, 0, 0),
            axis(0, 0, 1),
            None,
            AttachmentRole::Mounting,
        )
        .expect("child axis");
        let parent = AttachmentFrame::new(
            "parent",
            point(5, 2, 0),
            axis(1, 0, 0),
            None,
            AttachmentRole::Mounting,
        )
        .expect("parent axis");
        let placement = child.mate(&parent).expect("mate");
        let origin = placement
            .transform_point3(&child.origin)
            .expect("origin transforms");
        assert_eq!(real_eq(&origin.x, &Real::from(5)), Some(true));
        assert_eq!(real_eq(&origin.y, &Real::from(2)), Some(true));
        assert_eq!(real_eq(&origin.z, &Real::zero()), Some(true));

        let mapped = placement.transform_direction3(&child.axis);
        let cross = mapped.cross(&parent.axis);
        assert_eq!(vector_is_zero(&cross, "axis cross product"), Ok(true));
        let same_direction = mapped.dot(&parent.axis);
        assert_eq!(
            crate::parts::scalar::real_gt(&same_direction, &Real::zero()),
            Some(true)
        );
    }
}
