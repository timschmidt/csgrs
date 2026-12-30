//! Native line/arc point-location support for regions with assigned contour roles.

use crate::bbox::{Aabb2, aabb_decided_misses_point, contour_query_bounds};
use crate::{
    Classification, Contour2, ContourPointLocation, CurveContext, Point2, UncertaintyReason,
};

/// Point location relative to a planar region.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RegionPointLocation {
    /// The point is outside the filled region.
    Outside,
    /// The point lies on a material or hole boundary.
    Boundary,
    /// The point is inside the filled region.
    Inside,
}

/// Native line and arc contours grouped by the roles assigned during
/// construction or lowering from [`crate::CurveRegion2`].
///
/// Each contour uses its own fill rule. Away from boundaries the depth
/// counts containing material contours minus containing holes. Positive
/// depth is inside. An island inside a hole contributes another material
/// contour. The caller establishes these roles before a query.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct LineArcRegion2 {
    /// Each containing material contour contributes one to the query depth.
    material_contours: Vec<Contour2>,
    /// Each containing hole contour subtracts one from the query depth.
    hole_contours: Vec<Contour2>,
}

impl LineArcRegion2 {
    /// Constructs an empty region.
    pub const fn empty() -> Self {
        Self {
            material_contours: Vec::new(),
            hole_contours: Vec::new(),
        }
    }

    /// Store the supplied contour roles as given. Construction performs no arrangement or validation.
    pub const fn new(material_contours: Vec<Contour2>, hole_contours: Vec<Contour2>) -> Self {
        Self {
            material_contours,
            hole_contours,
        }
    }

    /// Transfer the material and hole buffers into region admission.
    /// Moving both preserves contour order, fill rules and segment storage.
    pub(crate) fn into_contours(self) -> (Vec<Contour2>, Vec<Contour2>) {
        (self.material_contours, self.hole_contours)
    }

    /// Borrow the positive contributions in their supplied order.
    pub fn material_contours(&self) -> &[Contour2] {
        &self.material_contours
    }

    /// Borrow the negative contributions in their supplied order.
    pub fn hole_contours(&self) -> &[Contour2] {
        &self.hole_contours
    }

    /// Borrow material contours first and holes second. Repeating this
    /// traversal preserves source order without collecting reference lists.
    pub(crate) fn contours(&self) -> impl Iterator<Item = &Contour2> + Clone {
        self.material_contours.iter().chain(&self.hole_contours)
    }

    /// Scan material before holes. A boundary hit decides the result even
    /// at positive depth. An earlier undecided predicate stops the scan.
    /// Without a hit, only positive final depth counts as inside.
    pub fn classify_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<RegionPointLocation> {
        let depth = match self.signed_depth(point, policy) {
            Classification::Decided(depth) => depth,
            Classification::Uncertain(UncertaintyReason::Boundary) => {
                return Classification::Decided(RegionPointLocation::Boundary);
            }
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        };

        Classification::Decided(if depth > 0 {
            RegionPointLocation::Inside
        } else {
            RegionPointLocation::Outside
        })
    }

    /// Keep role counts even for empty regions. A missing geometric bound
    /// leaves the box flag clear. Storage or work denial blocks the scan.
    pub fn structural_facts(&self) -> Classification<crate::RegionFacts> {
        crate::prepared::region_facts(self)
    }

    /// Returns signed containment depth for non-boundary points.
    ///
    /// A decided box miss skips that contour. A boundary hit stops the scan with
    /// `Uncertain(Boundary)`. Each contour contributes at most one in magnitude,
    /// so the two addressable slices bound every intermediate signed count.
    /// Storage or work denial blocks even an otherwise decisive exclusion.
    fn signed_depth(&self, point: &Point2, policy: &CurveContext) -> Classification<isize> {
        crate::policy::classify_with_work(|| {
            if let Some(bounds) = decided!(crate::policy::optional_coordinate_proof(
                Aabb2::from_region(self)
            )) && aabb_decided_misses_point(&bounds, point, policy)
            {
                return Classification::Decided(0);
            }
            let mut depth = 0;
            for (contours, sign) in [(&self.material_contours, 1), (&self.hole_contours, -1)] {
                for contour in contours {
                    if let Some(bounds) = decided!(contour_query_bounds(contour))
                        && aabb_decided_misses_point(&bounds, point, policy)
                    {
                        continue;
                    }
                    match decided!(contour.classify_point_with_policy(point, policy)) {
                        ContourPointLocation::Inside => depth += sign,
                        ContourPointLocation::Outside => {}
                        ContourPointLocation::Boundary => {
                            return Classification::Uncertain(UncertaintyReason::Boundary);
                        }
                    }
                }
            }
            Classification::Decided(depth)
        })
    }
}
