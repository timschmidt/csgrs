//! Validation used by the topology builder and by replay of stored models.
//! Edge-use checks bind a spatial edge to its pcurve and surface. Wires
//! establish chart topology, while shell and solid checks use incidence,
//! orientation and family-specific evidence for the enclosed material.

mod analytic_image;
mod axial_shell;
mod cone;
mod convex_groups;
mod cylinder;
mod image;
mod loft;
mod periodic_rectangles;
mod planar;
mod prism;
mod prism_topology;
mod rectangular_cover;
#[cfg(test)]
mod rectangular_cover_tests;
mod retained_revolution;
mod revolution;
mod sector;
mod shell;
mod sphere;
mod sphere_cylinder;
mod sweep;
mod tensor;
mod tensor_graph;
mod torus;
mod wire;
#[cfg(test)]
mod wire_tests;
