//! Check finite exports of Boolean results and catalog shapes.

use csgrs::{GeometryContext, curve};
use hypercurve::CurveRegion2;

/// Check every material and hole coordinate if projection succeeds. A failed
/// projection leaves the region available to the separate mesh consumers.
pub(super) fn assert_curve_finite(region: &CurveRegion2, context: GeometryContext) {
    let Ok(profiles) = curve::try_finite_profiles(region, context) else {
        return;
    };
    let profiles = profiles.into_value();
    for ring in profiles.iter().flat_map(|profile| {
        std::iter::once(profile.material().points())
            .chain(profile.holes().iter().map(|hole| hole.points()))
    }) {
        for point in ring {
            assert!(point[0].is_finite());
            assert!(point[1].is_finite());
        }
    }
}
