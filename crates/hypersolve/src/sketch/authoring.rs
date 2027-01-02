//! Author a sketch in insertion order. Component constructors check handle space
//! before adding parameters. Entity references stay unresolved until a consumer
//! needs them. Only a constraint's own role can turn it into a reference.

use hyperreal::Real;

use super::{
    SketchArcOfCircle2, SketchCircle2, SketchConstraint, SketchConstraintHandle,
    SketchConstraintKind, SketchCubic2, SketchCubic3, SketchDistance, SketchEntity,
    SketchEntityDomain, SketchEntityHandle, SketchEntityKind, SketchGroupHandle,
    SketchLineSegment2, SketchLineSegment3, SketchNormal2, SketchNormal3, SketchParameter,
    SketchParameterDomain, SketchParameterHandle, SketchPoint2, SketchPoint3,
    SketchRoundTripMetadata, SketchRoundTripRole, SketchSolveProblem, SketchWorkplane,
};
use crate::model::HandleCapacityError;

impl SketchSolveProblem {
    /// Create a sketch with empty parameter, entity and constraint tables.
    pub fn new() -> Self {
        Self::default()
    }

    /// Borrow the parameters in the order used to create generic solver variables.
    pub fn parameters(&self) -> &[SketchParameter] {
        &self.parameters
    }

    /// Borrow the authored entity definitions in entity-handle order.
    pub fn entities(&self) -> &[SketchEntity] {
        &self.entities
    }

    /// Borrow the source constraints in lowering order, including inactive and reference constraints.
    pub fn constraints(&self) -> &[SketchConstraint] {
        &self.constraints
    }

    /// Check proposed additions to the parameter, entity and constraint tables, in that order.
    ///
    /// Each resulting length must fit `usize` and each occupied index must fit `u32`.
    /// The first table that fails supplies the error. This check allocates nothing and
    /// applies to the current lengths. It reserves neither handles nor memory.
    /// Compound constructors consume one entity and
    /// one parameter for a distance, two for a planar point or normal, three for a
    /// spatial point and four for a spatial quaternion normal. Other entity constructors
    /// reference existing definitions. Each constraint builder consumes one constraint.
    ///
    /// ```
    /// use hypersolve::{HandleCapacityError, SketchSolveProblem};
    /// let mut sketch = SketchSolveProblem::new();
    /// sketch.check_capacity(4, 2, 1)?;
    /// let a = sketch.add_point2d("a", 0.into(), 0.into());
    /// let b = sketch.add_point2d("b", 0.into(), 0.into());
    /// sketch.add_points_coincident("join", a, b);
    /// # Ok::<(), HandleCapacityError>(())
    /// ```
    pub fn check_capacity(
        &self,
        additional_parameters: usize,
        additional_entities: usize,
        additional_constraints: usize,
    ) -> Result<(), HandleCapacityError> {
        HandleCapacityError::Parameters
            .check_growth(self.parameters.len(), additional_parameters)?;
        HandleCapacityError::Entities.check_growth(self.entities.len(), additional_entities)?;
        HandleCapacityError::Constraints
            .check_growth(self.constraints.len(), additional_constraints)
    }

    /// Append an unfixed scalar parameter outside any group and retain its exact initial value.
    pub fn add_parameter(&mut self, name: impl Into<String>, value: Real) -> SketchParameterHandle {
        self.add_parameter_in_group(name, value, None)
    }

    /// Append an unfixed parameter with the supplied group label, empty domain list and default metadata.
    pub fn add_parameter_in_group(
        &mut self,
        name: impl Into<String>,
        value: Real,
        group: Option<SketchGroupHandle>,
    ) -> SketchParameterHandle {
        let handle = SketchParameterHandle(
            HandleCapacityError::Parameters
                .index(self.parameters.len())
                .expect("sketch parameter handle space exhausted"),
        );
        self.parameters.push(SketchParameter {
            handle,
            group,
            name: name.into(),
            value,
            fixed: false,
            domains: Vec::new(),
            metadata: SketchRoundTripMetadata::default(),
        });
        handle
    }

    /// Append a preflight check on the retained value. A
    /// [lock domain](SketchParameterDomain::Locked) alone leaves the lowered
    /// variable free. Use [`Self::lock_parameter`] to set its fixed flag too.
    ///
    /// Returns `false` if the index is outside this sketch’s parameter table. The domain is stored at the sketch
    /// layer and does not generate a residual row by itself; callers can run
    /// [`crate::preflight_sketch_parameter_domains`] before lowering or
    /// numerical iteration.
    pub fn add_parameter_domain(
        &mut self,
        handle: SketchParameterHandle,
        domain: SketchParameterDomain,
    ) -> bool {
        let Some(parameter) = self.parameters.get_mut(handle.0 as usize) else {
            return false;
        };
        parameter.domains.push(domain);
        true
    }

    /// Lock a retained parameter to its current exact value.
    ///
    /// This marks the lowered solver variable as fixed and records a
    /// [`SketchParameterDomain::Locked`] preflight obligation using the current
    /// value. An absent index returns `false`. Each successful call appends a lock obligation.
    pub fn lock_parameter(&mut self, handle: SketchParameterHandle) -> bool {
        let Some(parameter) = self.parameters.get_mut(handle.0 as usize) else {
            return false;
        };
        parameter.fixed = true;
        parameter.domains.push(SketchParameterDomain::Locked {
            value: parameter.value.clone(),
        });
        true
    }

    /// Attach round-trip metadata to a retained parameter.
    ///
    /// Returns `false` for an absent parameter index. Metadata is kept
    /// on the semantic sketch layer and is not interpreted as proof data during
    /// lowering.
    pub fn set_parameter_metadata(
        &mut self,
        handle: SketchParameterHandle,
        metadata: SketchRoundTripMetadata,
    ) -> bool {
        let Some(parameter) = self.parameters.get_mut(handle.0 as usize) else {
            return false;
        };
        parameter.metadata = metadata;
        true
    }

    /// Admit every component and the entity that will own them before appending the first
    /// parameter. Component order sets both the parameter indices and the returned handle order.
    fn add_entity_parameters<const N: usize>(
        &mut self,
        name: &str,
        components: [(&str, Real); N],
    ) -> [SketchParameterHandle; N] {
        self.check_capacity(N, 1, 0)
            .expect("insufficient sketch handle space for entity");
        components.map(|(axis, value)| self.add_parameter(format!("{name}.{axis}"), value))
    }

    /// Append x and y parameters, in that order, and a planar point referring to both.
    pub fn add_point2d(&mut self, name: impl Into<String>, x: Real, y: Real) -> SketchEntityHandle {
        let name = name.into();
        let [x, y] = self.add_entity_parameters(&name, [("x", x), ("y", y)]);
        self.add_entity(name, SketchEntityKind::Point2D(SketchPoint2 { x, y }))
    }

    /// Append x, y and z parameters in axis order, then a spatial point referring to them.
    pub fn add_point3d(
        &mut self,
        name: impl Into<String>,
        x: Real,
        y: Real,
        z: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let [x, y, z] = self.add_entity_parameters(&name, [("x", x), ("y", y), ("z", z)]);
        self.add_entity(name, SketchEntityKind::Point3D(SketchPoint3 { x, y, z }))
    }

    /// Wrap a new scalar parameter named `<name>.value` in a distance entity. Its sign is unrestricted at construction.
    pub fn add_distance(&mut self, name: impl Into<String>, value: Real) -> SketchEntityHandle {
        let name = name.into();
        let [value] = self.add_entity_parameters(&name, [("value", value)]);
        self.add_entity(name, SketchEntityKind::Distance(SketchDistance { value }))
    }

    /// Store the two supplied components as separate parameters. Direction length is checked by its consumer.
    pub fn add_normal2d(
        &mut self,
        name: impl Into<String>,
        x: Real,
        y: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let [x, y] = self.add_entity_parameters(&name, [("x", x), ("y", y)]);
        self.add_entity(name, SketchEntityKind::Normal2D(SketchNormal2 { x, y }))
    }

    /// Add a retained 3D normal/quaternion and its component parameters.
    ///
    /// The parameters are stored in scalar-first order. Projected metric constraints add
    /// a unit-quaternion equation evaluated at the candidate.
    pub fn add_normal3d(
        &mut self,
        name: impl Into<String>,
        w: Real,
        x: Real,
        y: Real,
        z: Real,
    ) -> SketchEntityHandle {
        let name = name.into();
        let [w, x, y, z] =
            self.add_entity_parameters(&name, [("w", w), ("x", x), ("y", y), ("z", z)]);
        self.add_entity(
            name,
            SketchEntityKind::Normal3D(SketchNormal3 { w, x, y, z }),
        )
    }

    /// Record the start and end handles for a directed planar segment. The endpoints may coincide.
    pub fn add_line_segment2(
        &mut self,
        name: impl Into<String>,
        start: SketchEntityHandle,
        end: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::LineSegment2(SketchLineSegment2 { start, end }),
        )
    }

    /// Record the start and end handles for a spatial segment. A projection may have zero length.
    pub fn add_line_segment3(
        &mut self,
        name: impl Into<String>,
        start: SketchEntityHandle,
        end: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::LineSegment3(SketchLineSegment3 { start, end }),
        )
    }

    /// Record four planar Bézier controls in parameter order, from the start point to the end point.
    pub fn add_cubic2(
        &mut self,
        name: impl Into<String>,
        p0: SketchEntityHandle,
        p1: SketchEntityHandle,
        p2: SketchEntityHandle,
        p3: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::Cubic2(SketchCubic2 { p0, p1, p2, p3 }),
        )
    }

    /// Record four spatial Bézier controls in parameter order for later evaluation or projection.
    pub fn add_cubic3(
        &mut self,
        name: impl Into<String>,
        p0: SketchEntityHandle,
        p1: SketchEntityHandle,
        p2: SketchEntityHandle,
        p3: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::Cubic3(SketchCubic3 { p0, p1, p2, p3 }),
        )
    }

    /// Record the planar center and radius-entity handles. The consuming relation supplies its radius domain.
    pub fn add_circle2(
        &mut self,
        name: impl Into<String>,
        center: SketchEntityHandle,
        radius: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::Circle2(SketchCircle2 { center, radius }),
        )
    }

    /// Record the planar center, ordered endpoints and radius entity. A sweep-sensitive constraint supplies its branch.
    pub fn add_arc_of_circle2(
        &mut self,
        name: impl Into<String>,
        center: SketchEntityHandle,
        start: SketchEntityHandle,
        end: SketchEntityHandle,
        radius: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::ArcOfCircle2(SketchArcOfCircle2 {
                center,
                start,
                end,
                radius,
            }),
        )
    }

    /// Record a spatial origin and quaternion normal. Consumers resolve both references when building frame expressions.
    pub fn add_workplane(
        &mut self,
        name: impl Into<String>,
        origin: SketchEntityHandle,
        normal: SketchEntityHandle,
    ) -> SketchEntityHandle {
        self.add_entity(
            name,
            SketchEntityKind::Workplane(SketchWorkplane { origin, normal }),
        )
    }

    /// Append the entity definition with no group or domain obligations and default round-trip metadata.
    pub fn add_entity(
        &mut self,
        name: impl Into<String>,
        kind: SketchEntityKind,
    ) -> SketchEntityHandle {
        let handle = SketchEntityHandle(
            HandleCapacityError::Entities
                .index(self.entities.len())
                .expect("sketch entity handle space exhausted"),
        );
        self.entities.push(SketchEntity {
            handle,
            group: None,
            name: name.into(),
            kind,
            domains: Vec::new(),
            metadata: SketchRoundTripMetadata::default(),
        });
        handle
    }

    /// Attach an exact preflight domain obligation to a retained entity.
    ///
    /// Returns `false` if the index is outside this sketch’s entity table. The obligation is stored at the
    /// semantic sketch layer and does not generate residual rows by itself;
    /// callers can run [`crate::preflight_sketch_entity_domains`] before
    /// lowering or numerical iteration.
    pub fn add_entity_domain(
        &mut self,
        handle: SketchEntityHandle,
        domain: SketchEntityDomain,
    ) -> bool {
        let Some(entity) = self.entities.get_mut(handle.0 as usize) else {
            return false;
        };
        entity.domains.push(domain);
        true
    }

    /// Attach round-trip metadata to a retained entity.
    ///
    /// Returns `false` for an absent entity index. The role describes this
    /// entity. It cannot suppress preflight checks or constraints that use it.
    pub fn set_entity_metadata(
        &mut self,
        handle: SketchEntityHandle,
        metadata: SketchRoundTripMetadata,
    ) -> bool {
        let Some(entity) = self.entities.get_mut(handle.0 as usize) else {
            return false;
        };
        entity.metadata = metadata;
        true
    }

    /// Append a source constraint and return its stable index. A reference constraint produces
    /// a diagnostic row. For a driving constraint, lowering copies `active` to its residuals
    /// and resolves the operands required by its kind. See [batch capacity](Self::check_capacity).
    pub fn add_constraint(
        &mut self,
        name: impl Into<String>,
        kind: SketchConstraintKind,
        reference: bool,
        active: bool,
    ) -> SketchConstraintHandle {
        let handle = SketchConstraintHandle(
            HandleCapacityError::Constraints
                .index(self.constraints.len())
                .expect("sketch constraint handle space exhausted"),
        );
        self.constraints.push(SketchConstraint {
            handle,
            group: None,
            name: name.into(),
            reference,
            active,
            kind,
            metadata: SketchRoundTripMetadata::default(),
        });
        handle
    }

    /// Replace the metadata for an existing constraint, returning false for an unknown handle.
    ///
    /// Assigning [a reference dimension](SketchRoundTripRole::ReferenceDimension) or
    /// [a diagnostic](SketchRoundTripRole::DiagnosticOnly) sets the constraint's
    /// reference flag. Both extraction and lowering then skip operand lookup and
    /// produce no equations. Later metadata replacements preserve that flag.
    /// A comment alone leaves the constraint's participation unchanged.
    pub fn set_constraint_metadata(
        &mut self,
        handle: SketchConstraintHandle,
        metadata: SketchRoundTripMetadata,
    ) -> bool {
        let Some(constraint) = self.constraints.get_mut(handle.0 as usize) else {
            return false;
        };
        if matches!(
            metadata.role,
            SketchRoundTripRole::ReferenceDimension | SketchRoundTripRole::DiagnosticOnly
        ) {
            constraint.reference = true;
        }
        constraint.metadata = metadata;
        true
    }
}
