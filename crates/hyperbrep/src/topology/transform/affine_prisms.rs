//! Exact representation transport for cylinder walls of affine prism images.
use super::*;

/// Replacement supports in source order and the solid slots whose
/// cylinder and revolution proofs no longer describe those supports.
/// All incidence, curves and other certificates remain in the source.
pub(super) struct PrismConversion {
    /// Every original cylinder becomes an extrusion in its existing slot.
    pub(super) surfaces: Vec<Surface>,
    /// One entry per solid, including those with no cylindrical faces.
    pub(super) converted: Vec<bool>,
}

impl ArenaModel {
    /// Express trimmed cylinder walls as extrusions before retrying an affine
    /// transform. Every solid using a cylindrical face needs a prism proof.
    /// The new circular profile spans the angular bounds of all uses of the
    /// surface, including distant periodic lifts. A cylinder without boundary
    /// uses has no such interval and returns an unsupported-transform error.
    /// Transport of the resulting profile and other carriers must still succeed.
    pub(super) fn cylinder_prisms_as_extrusions(&self) -> Result<PrismConversion, GeometryError> {
        let mut converted = reserved_geometry_buffer(self.data.solids.len())?;
        for (index, solid) in self.data.solids.iter().enumerate() {
            let has_cylinder = std::iter::once(solid.outer)
                .chain(solid.voids.iter().copied())
                .flat_map(|shell| &self.data.shells[shell.index()].faces)
                .any(|face| {
                    self.data.surfaces[self.data.faces[face.index()].surface.index()].kind()
                        == SurfaceKind::Cylinder
                });
            if has_cylinder && self.data.certified_prisms[index].is_none() {
                return Err(GeometryError::UnsupportedTransform);
            }
            converted.push(has_cylinder);
        }
        let mut surfaces = reserved_geometry_buffer(self.data.surfaces.len())?;
        for (index, surface) in self.data.surfaces.iter().enumerate() {
            if surface.kind() != SurfaceKind::Cylinder {
                surfaces.push(surface.clone());
                continue;
            }
            let SurfaceExactData::Cylinder {
                origin,
                x,
                y,
                axis,
                radius,
            } = surface.exact_data()
            else {
                return Err(GeometryError::UnsupportedTransform);
            };
            let mut limits: Option<(Real, Real)> = None;
            for face in &self.data.faces {
                if face.surface.index() != index {
                    continue;
                }
                for wire in face.boundary_wires() {
                    for usage in &self.data.wires[wire.index()].edge_uses {
                        let pcurve =
                            &self.data.pcurves[self.data.edge_uses[usage.index()].pcurve.index()];
                        let bounds = pcurve.curve().bounds().map_err(GeometryError::from)?;
                        if let Some((lower, upper)) = &mut limits {
                            if decided_model_order(compare_reals(
                                bounds.min_x(),
                                lower,
                                crate::STRICT_PREDICATES,
                            ))? == std::cmp::Ordering::Less
                            {
                                *lower = bounds.min_x().clone();
                            }
                            if decided_model_order(compare_reals(
                                bounds.max_x(),
                                upper,
                                crate::STRICT_PREDICATES,
                            ))? == std::cmp::Ordering::Greater
                            {
                                *upper = bounds.max_x().clone();
                            }
                        } else {
                            limits = Some((bounds.min_x().clone(), bounds.max_x().clone()));
                        }
                    }
                }
            }
            let Some((lower, upper)) = limits else {
                return Err(GeometryError::UnsupportedTransform);
            };
            let profile = Curve3::circle_arc(origin, x, y, radius, lower, upper)?;
            // S(u,v) = origin + radius*(x*cos(u)+y*sin(u)) + axis*v
            // is unchanged on every complete trim image and has the same
            // oriented normal. No pcurve or edge correspondence is refitted.
            surfaces.push(Surface::extrusion(profile, axis)?);
        }
        Ok(PrismConversion {
            surfaces,
            converted,
        })
    }
}
