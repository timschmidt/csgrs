//! Native line/arc point-location support for regions with assigned contour roles.

use crate::bbox::{Aabb2, aabb_decided_misses_point, decided_contour_aabb};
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

/// An owned planar region with explicit material and hole contour bins.
///
/// The bins are signed by role, not by trusting contour orientation. A point's
/// depth is the number of containing material contours minus the number of
/// containing hole contours. Positive depth is inside; zero or negative depth
/// is outside. This intentionally supports nested islands by putting the inner
/// island contour back in the material bin.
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

    /// Returns material contours.
    pub fn material_contours(&self) -> &[Contour2] {
        &self.material_contours
    }

    /// Returns hole contours.
    pub fn hole_contours(&self) -> &[Contour2] {
        &self.hole_contours
    }

    /// Collect references to the two contour bins for a point or structural query.
    pub fn as_view(&self) -> RegionView2<'_> {
        RegionView2::new(&self.material_contours, &self.hole_contours)
    }

    /// Classify through the borrowed view, preserving a boundary hit or undecided contour predicate.
    pub fn classify_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<RegionPointLocation> {
        self.as_view().classify_point(point, policy)
    }

    /// Compute the contour counts and availability of decided bounds through the borrowed view.
    pub fn structural_facts(&self) -> crate::RegionFacts {
        self.as_view().structural_facts()
    }
}

/// Borrowed view over material and hole contours.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RegionView2<'a> {
    /// Borrowed material contours in the caller’s iteration order.
    material_contours: Vec<&'a Contour2>,
    /// Borrowed holes, visited after all material contours.
    hole_contours: Vec<&'a Contour2>,
}

impl<'a> RegionView2<'a> {
    /// Constructs a borrowed view from explicit material and hole contour slices.
    pub fn new(material_contours: &'a [Contour2], hole_contours: &'a [Contour2]) -> Self {
        Self::from_contours(material_contours, hole_contours)
    }

    /// Collect each iterator once, retaining its order and any repeated contour references.
    pub fn from_contours<I, J>(material_contours: I, hole_contours: J) -> Self
    where
        I: IntoIterator<Item = &'a Contour2>,
        J: IntoIterator<Item = &'a Contour2>,
    {
        Self {
            material_contours: material_contours.into_iter().collect(),
            hole_contours: hole_contours.into_iter().collect(),
        }
    }

    /// Returns material contours.
    pub fn material_contours(&self) -> &[&'a Contour2] {
        &self.material_contours
    }

    /// Returns hole contours.
    pub fn hole_contours(&self) -> &[&'a Contour2] {
        &self.hole_contours
    }

    /// Return Boundary for a boundary hit, Inside for positive depth, or Outside otherwise.
    /// Propagate an earlier undecided contour predicate.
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

    /// Summarize native contour structure and whether every bounding box can be combined.
    pub fn structural_facts(&self) -> crate::RegionFacts {
        crate::prepared::region_view_facts(self)
    }

    /// Returns signed containment depth for non-boundary points.
    ///
    /// A decided box miss skips that contour. A boundary hit stops the scan with
    /// `Uncertain(Boundary)`. Each contour contributes at most one in magnitude,
    /// so the two addressable slices bound every intermediate signed count.
    pub fn signed_depth(&self, point: &Point2, policy: &CurveContext) -> Classification<isize> {
        if let Ok(Classification::Decided(region_bbox)) = Aabb2::from_region_view(self)
            && aabb_decided_misses_point(&region_bbox, point, policy)
        {
            return Classification::Decided(0);
        }

        let mut depth = 0;

        for contour in &self.material_contours {
            if contour_aabb_misses_point(contour, point, policy) {
                continue;
            }

            match contour.classify_point_with_policy(point, policy) {
                Classification::Decided(ContourPointLocation::Inside) => depth += 1,
                Classification::Decided(ContourPointLocation::Outside) => {}
                Classification::Decided(ContourPointLocation::Boundary) => {
                    return Classification::Uncertain(UncertaintyReason::Boundary);
                }
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
        }

        for contour in &self.hole_contours {
            if contour_aabb_misses_point(contour, point, policy) {
                continue;
            }

            match contour.classify_point_with_policy(point, policy) {
                Classification::Decided(ContourPointLocation::Inside) => depth -= 1,
                Classification::Decided(ContourPointLocation::Outside) => {}
                Classification::Decided(ContourPointLocation::Boundary) => {
                    return Classification::Uncertain(UncertaintyReason::Boundary);
                }
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
        }

        Classification::Decided(depth)
    }
}

/// Reject a contour only when its available box proves the point is outside.
fn contour_aabb_misses_point(contour: &Contour2, point: &Point2, policy: &CurveContext) -> bool {
    decided_contour_aabb(contour)
        .as_ref()
        .is_some_and(|bbox| aabb_decided_misses_point(bbox, point, policy))
}
