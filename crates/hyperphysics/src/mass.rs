//! Exact uniform-density mass-property reports.

use std::array::from_fn;
use std::borrow::Borrow;
use std::cell::RefCell;
use std::sync::Arc;

use hyperlattice::{Point3, Vector3};
use hyperreal::{CertifiedRealSign, Real, RealSign};

use crate::{ClosedTriangleMesh3, ExactMaterial, PhysicsError, PhysicsResult, Triangle3};

/// One successful native-mesh integration. Owning both buffers prevents address
/// reuse while the report is available for lookup on this thread.
#[derive(Clone)]
struct CachedTriangleMeshMassProperties {
    /// Input coordinates retained in their original allocation.
    positions: Arc<hypermesh::MeshRows<Point3>>,
    /// Oriented indices retained in their original allocation.
    triangles: Arc<hypermesh::MeshRows<hypermesh::Triangle>>,
    /// Strictly positive density compared by Hyperreal structural equality.
    density: Real,
    /// Integral values and the signed-volume evidence returned on a hit.
    report: MassPropertyReport3,
}

thread_local! {
    /// Up to eight successful reports per thread, in insertion order. A cache hit
    /// clones the report without moving it or repeating admission.
    static TRIANGLE_MESH_MASS_PROPERTIES: RefCell<Vec<CachedTriangleMeshMassProperties>> =
        const { RefCell::new(Vec::new()) };
}

/// Six independent components of a symmetric 3D inertia tensor. The three
/// off-diagonal entries are the negative integrals of the coordinate products
/// against mass, measured relative to the tensor origin.
#[derive(Clone, Debug, PartialEq)]
pub struct SymmetricInertia3 {
    /// Moment around the x axis.
    pub xx: Real,
    /// Moment around the y axis.
    pub yy: Real,
    /// Moment around the z axis.
    pub zz: Real,
    /// Product component `Ixy`.
    pub xy: Real,
    /// Product component `Ixz`.
    pub xz: Real,
    /// Product component `Iyz`.
    pub yz: Real,
}

/// Certificate attached to a mass-property report.
#[derive(Clone, Debug, PartialEq)]
pub struct MassPropertyCertificate3 {
    /// Construction qualifications of the input mesh. Direct triangle lists have
    /// untracked history. The volume sign below concerns the supplied coordinates.
    pub construction: hypermesh::ConstructionEvidence,
    /// Number of oriented triangles consumed.
    pub triangle_count: usize,
    /// Sign proof for the accumulated signed volume.
    pub signed_volume_sign: CertifiedRealSign,
    /// Whether the final physical integrals were flipped from inward winding.
    pub orientation_was_negative: bool,
}

/// Uniform-density mass properties for a closed oriented triangle mesh.
#[derive(Clone, Debug, PartialEq)]
pub struct MassPropertyReport3 {
    /// Certified positive density used by the report.
    pub density: Real,
    /// Non-negative enclosed volume.
    pub volume: Real,
    /// Oriented volume before absolute-value normalization.
    pub signed_volume: Real,
    /// Total mass.
    pub mass: Real,
    /// Exact center of mass.
    pub center_of_mass: Vector3,
    /// Inertia tensor about the coordinate origin.
    pub inertia_about_origin: SymmetricInertia3,
    /// Inertia tensor about the center of mass.
    pub inertia_about_center_of_mass: SymmetricInertia3,
    /// Audit certificate for the report.
    pub certificate: MassPropertyCertificate3,
}

impl SymmetricInertia3 {
    /// Returns an all-zero tensor.
    pub fn zero() -> Self {
        Self {
            xx: Real::zero(),
            yy: Real::zero(),
            zz: Real::zero(),
            xy: Real::zero(),
            xz: Real::zero(),
            yz: Real::zero(),
        }
    }

    /// Multiply every component by the same exact factor to apply uniform density.
    fn scale(self, factor: &Real) -> Self {
        Self {
            xx: &self.xx * factor,
            yy: &self.yy * factor,
            zz: &self.zz * factor,
            xy: &self.xy * factor,
            xz: &self.xz * factor,
            yz: &self.yz * factor,
        }
    }

    /// Translate an origin tensor to the mass center by subtracting the parallel-axis term.
    fn sub_parallel_axis(self, mass: &Real, center: &Vector3) -> Self {
        let cx2 = &center[0] * &center[0];
        let cy2 = &center[1] * &center[1];
        let cz2 = &center[2] * &center[2];
        let cxy = &center[0] * &center[1];
        let cxz = &center[0] * &center[2];
        let cyz = &center[1] * &center[2];
        Self {
            xx: self.xx - (mass * &(cy2.clone() + cz2.clone())),
            yy: self.yy - (mass * &(cx2.clone() + cz2)),
            zz: self.zz - (mass * &(cx2 + cy2)),
            xy: self.xy + (mass * &cxy),
            xz: self.xz + (mass * &cxz),
            yz: self.yz + (mass * &cyz),
        }
    }
}

impl ClosedTriangleMesh3 {
    /// Computes exact uniform-density volume, center of mass, and inertia.
    ///
    /// The mesh is decomposed into oriented tetrahedra with one vertex at the
    /// origin. Volume, first moments, and second moments are accumulated over
    /// those tetrahedra using exact [`Real`] arithmetic. The divergence and
    /// integral formulas assume the caller supplies a closed, consistently
    /// oriented boundary with the intended winding multiplicity. The sign
    /// certificate covers the algebraic volume sum. A global orientation
    /// reversal is normalized after accumulation.
    ///
    /// Requires a certified positive density and a decidable, nonzero signed
    /// volume. An undecided volume error records the requested binary precision floor. Arithmetic
    /// cost and retained scalar storage depend on the coordinates and facets.
    pub fn uniform_density_mass_properties(
        &self,
        density: Real,
    ) -> PhysicsResult<MassPropertyReport3> {
        Self::integrate_facets(self.triangles().iter(), density)
    }

    /// Accumulate the moments of a nonempty, index-validated facet sequence in
    /// traversal order. Facets may be borrowed from the physics carrier or
    /// produced one at a time from immutable native position and index buffers.
    fn integrate_facets<T: Borrow<Triangle3>>(
        facets: impl ExactSizeIterator<Item = T>,
        density: Real,
    ) -> PhysicsResult<MassPropertyReport3> {
        let triangle_count = facets.len();
        crate::material::require_positive_density(&density)?;

        let mut signed_volume_numerator = Real::zero();
        let mut first_moment_numerator = Vector3::zero();
        let mut second_moment_numerators: [[Real; 3]; 3] = from_fn(|_| from_fn(|_| Real::zero()));

        for triangle in facets {
            let [a, b, c] = triangle.borrow().vertices();
            let det = determinant3(a, b, c);
            signed_volume_numerator =
                Real::signed_product_sum([true, true], [[&signed_volume_numerator], [&det]]);

            let vertex_sum = Vector3::new(from_fn(|axis| {
                Real::signed_product_sum([true, true, true], [[&a[axis]], [&b[axis]], [&c[axis]]])
            }));
            first_moment_numerator = Vector3::new(from_fn(|axis| {
                Real::signed_product_sum(
                    [true, true],
                    [
                        [&first_moment_numerator[axis], &Real::one()],
                        [&vertex_sum[axis], &det],
                    ],
                )
            }));

            for (row_index, row) in second_moment_numerators.iter_mut().enumerate() {
                for (col_index, value) in row.iter_mut().enumerate().skip(row_index) {
                    let numerator =
                        tetra_second_moment_numerator(a, b, c, &vertex_sum, row_index, col_index);
                    *value = Real::signed_product_sum(
                        [true, true],
                        [[value, &Real::one()], [&det, &numerator]],
                    );
                }
            }
        }

        // All tetrahedra share these fixed integration denominators. Accumulate
        // their exact numerators first so the rational kernel performs ten
        // divisions per mesh rather than ten divisions per triangle.
        let signed_volume = div_exact(&signed_volume_numerator, 6)?;
        let first_moment = div_vector_by_real(first_moment_numerator, &Real::from(24))?;
        let second_moment_denominator = Real::from(120);
        let mut second_moments = from_fn(|_| from_fn(|_| Real::zero()));
        for (row_index, row) in second_moments.iter_mut().enumerate() {
            for (col_index, value) in row.iter_mut().enumerate().skip(row_index) {
                *value = div_real(
                    &second_moment_numerators[row_index][col_index],
                    &second_moment_denominator,
                )?;
            }
        }

        let sign_certificate = signed_volume
            .certified_sign_until(hyperlimit::PredicatePolicy::MAX_REFINEMENT_PRECISION);
        let sign = match sign_certificate {
            CertifiedRealSign::Known { sign, .. } => sign,
            CertifiedRealSign::Unknown { min_precision } => {
                return Err(PhysicsError::UnknownSignedVolume { min_precision });
            }
        };
        let orientation_was_negative = match sign {
            RealSign::Positive => false,
            RealSign::Negative => true,
            RealSign::Zero => return Err(PhysicsError::ZeroVolume),
        };

        let volume = if orientation_was_negative {
            -signed_volume.clone()
        } else {
            signed_volume.clone()
        };
        let center_of_mass = div_vector_by_real(first_moment, &signed_volume)?;
        if orientation_was_negative {
            for row in &mut second_moments {
                for value in row {
                    *value = -value.clone();
                }
            }
        }

        let mass = &density * &volume;
        let inertia_about_origin = inertia_from_second_moments(&second_moments).scale(&density);
        let inertia_about_center_of_mass = inertia_about_origin
            .clone()
            .sub_parallel_axis(&mass, &center_of_mass);

        Ok(MassPropertyReport3 {
            density,
            volume,
            signed_volume,
            mass,
            center_of_mass,
            inertia_about_origin,
            inertia_about_center_of_mass,
            certificate: MassPropertyCertificate3 {
                construction: hypermesh::ConstructionEvidence::UNTRACKED,
                triangle_count,
                signed_volume_sign: sign_certificate,
                orientation_was_negative,
            },
        })
    }

    /// Computes mass properties using a material's certified exact density.
    pub fn material_mass_properties(
        &self,
        material: &ExactMaterial,
    ) -> PhysicsResult<MassPropertyReport3> {
        self.uniform_density_mass_properties(material.density().clone())
    }
}

/// Computes and retains exact uniform-density properties for native Hypermesh
/// geometry.
///
/// Repeated queries against clones of the same immutable position and triangle
/// buffers and a structurally equal density reuse the report on the same
/// thread. Each entry retains strong references to both buffers. The cache
/// evicts the oldest insertion after eight entries per thread. A refused cache
/// table growth skips insertion and returns the completed report. Its retained
/// byte size depends on the meshes and their exact scalar graphs.
///
/// On a miss, empty input and invalid indices are rejected before density
/// admission or moment arithmetic. The integration reads one oriented facet
/// at a time from the immutable buffers and accumulates the same moments as
/// [`ClosedTriangleMesh3::uniform_density_mass_properties`]. Scalar arithmetic,
/// cloning and report retention can still allocate.
/// The caller supplies closure and winding. Failures do not populate the cache.
pub fn triangle_mesh_uniform_density_mass_properties(
    mesh: &hypermesh::TriangleMesh,
    density: Real,
) -> PhysicsResult<MassPropertyReport3> {
    let mut report = cached_triangle_mesh_integrals(mesh, density)?;
    report.certificate.construction = mesh.construction_evidence();
    Ok(report)
}

/// Reuse only coordinate-dependent integrals. The calling mesh may carry
/// additional construction qualifications even when both buffers match.
fn cached_triangle_mesh_integrals(
    mesh: &hypermesh::TriangleMesh,
    density: Real,
) -> PhysicsResult<MassPropertyReport3> {
    if let Some(report) = TRIANGLE_MESH_MASS_PROPERTIES.with_borrow(|entries| {
        entries
            .iter()
            .find(|entry| {
                Arc::ptr_eq(&entry.positions, &mesh.positions)
                    && Arc::ptr_eq(&entry.triangles, &mesh.triangles)
                    && entry.density == density
            })
            .map(|entry| entry.report.clone())
    }) {
        return Ok(report);
    }

    if mesh.triangles.is_empty() {
        return Err(PhysicsError::EmptyTriangleMesh);
    }
    for &triangle in mesh.triangles.iter() {
        mesh.triangle_points(triangle)
            .map_err(|_| PhysicsError::TriangleIndexOutOfBounds)?;
    }
    let facets = mesh.triangles.iter().map(|triangle| {
        Triangle3::new(
            triangle
                .indices()
                .map(|index| mesh.positions[index].to_vector()),
        )
    });
    let report = ClosedTriangleMesh3::integrate_facets(facets, density.clone())?;

    TRIANGLE_MESH_MASS_PROPERTIES.with_borrow_mut(|entries| {
        /// Maximum retained mesh/density combinations on the current thread.
        const CAPACITY: usize = 8;
        if entries.len() == CAPACITY {
            entries.remove(0);
        } else if entries.try_reserve(1).is_err() {
            return;
        }
        entries.push(CachedTriangleMeshMassProperties {
            positions: Arc::clone(&mesh.positions),
            triangles: Arc::clone(&mesh.triangles),
            density,
            report: report.clone(),
        });
    });
    Ok(report)
}

/// Six times the oriented volume of the tetrahedron with vertices 0, a, b and c.
fn determinant3(a: &Vector3, b: &Vector3, c: &Vector3) -> Real {
    Real::signed_product_sum(
        [true, false, true, false, true, false],
        [
            [&a[0], &b[1], &c[2]],
            [&a[0], &b[2], &c[1]],
            [&a[1], &b[2], &c[0]],
            [&a[1], &b[0], &c[2]],
            [&a[2], &b[0], &c[1]],
            [&a[2], &b[1], &c[0]],
        ],
    )
}

/// Coordinate product sum for axes row and col (each below three). Multiplication
/// by the oriented determinant and division by 120 integrates x_row * x_col.
fn tetra_second_moment_numerator(
    a: &Vector3,
    b: &Vector3,
    c: &Vector3,
    vertex_sum: &Vector3,
    row: usize,
    col: usize,
) -> Real {
    // sum(p_row * q_col, p,q) + sum(p_row * p_col, p)
    // is the original tetrahedral integral numerator with diagonal terms
    // weighted twice. Factoring the first sum as vertex_sum[row] *
    // vertex_sum[col] cuts nine products to four while preserving the exact
    // polynomial.
    Real::signed_product_sum(
        [true; 4],
        [
            [&vertex_sum[row], &vertex_sum[col]],
            [&a[row], &a[col]],
            [&b[row], &b[col]],
            [&c[row], &c[col]],
        ],
    )
}

/// Convert upper-triangular volume moments into the unit-density origin inertia.
fn inertia_from_second_moments(second: &[[Real; 3]; 3]) -> SymmetricInertia3 {
    SymmetricInertia3 {
        xx: second[1][1].clone() + second[2][2].clone(),
        yy: second[0][0].clone() + second[2][2].clone(),
        zz: second[0][0].clone() + second[1][1].clone(),
        xy: -second[0][1].clone(),
        xz: -second[0][2].clone(),
        yz: -second[1][2].clone(),
    }
}

/// Divide the three Cartesian moments in axis order, propagating the first scalar failure.
fn div_vector_by_real(vector: Vector3, rhs: &Real) -> PhysicsResult<Vector3> {
    Ok(Vector3::new([
        div_real(&vector[0], rhs)?,
        div_real(&vector[1], rhs)?,
        div_real(&vector[2], rhs)?,
    ]))
}

/// Lift the integer integration denominator exactly before dividing the accumulated moment.
fn div_exact(value: &Real, denominator: i32) -> PhysicsResult<Real> {
    div_real(value, &Real::from(denominator))
}

/// Divide exact moment scalars, keeping a rejected denominator distinct from an unresolved reciprocal.
fn div_real(lhs: &Real, rhs: &Real) -> PhysicsResult<Real> {
    (lhs / rhs).map_err(PhysicsError::MassPropertyDivision)
}

#[cfg(test)]
/// Diagnostic contract for the scalar divisions used in the moment integrals.
mod tests {
    use super::*;

    /// A retained trigonometric identity can leave reciprocal admission undecided.
    /// Preserve that scalar failure even if the numerator vanishes.
    #[test]
    fn undecided_denominator_is_distinct_from_proved_zero_volume() {
        let denominator = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        assert_eq!(
            (&Real::zero() / &denominator).unwrap_err(),
            hyperreal::Problem::UnknownZero
        );
        assert_eq!(
            div_real(&Real::zero(), &denominator).unwrap_err(),
            PhysicsError::MassPropertyDivision(hyperreal::Problem::UnknownZero)
        );
    }
}
