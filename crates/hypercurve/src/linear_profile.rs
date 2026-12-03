//! Lossless line-contour views of already classified material/hole profiles.

use crate::bezier_region::retained_line_fragment_segment;
use crate::{
    Classification, Contour2, CurveOperation2, CurveRegionBoundaryLoop2, CurveRegionProfile2,
    ExactCurveError, ExactCurveResult, Segment2, UncertaintyReason,
};

impl CurveRegionProfile2<'_> {
    /// Retain exact line segments and their material/hole ownership.
    ///
    /// Replays ownership and each native junction under the consuming policy.
    /// Returns `None` if any boundary lacks a native line certificate. This is
    /// a representation query, not permission to replace a curved boundary by
    /// display chords. No coordinate passes through a finite projection.
    pub fn linear_contours(&self) -> ExactCurveResult<Option<(Contour2, Vec<Contour2>)>> {
        /// Recover the exact line image of each fragment and replay their cyclic junctions.
        fn contour(
            boundary: &CurveRegionBoundaryLoop2,
            policy: &crate::CurveContext,
        ) -> ExactCurveResult<Option<Contour2>> {
            let mut segments = Vec::with_capacity(boundary.len());
            for fragment in boundary.fragments() {
                // Reuse the native line-image and selected-endpoint authority,
                // including authored lines stored as degree-elevated Beziers.
                let line = retained_line_fragment_segment(fragment, policy).map_err(|cause| {
                    ExactCurveError::invalid_unattributed(CurveOperation2::NativeTopology, cause)
                })?;
                match line {
                    Classification::Decided(line) => segments.push(Segment2::Line(line)),
                    Classification::Uncertain(UncertaintyReason::Unsupported) => return Ok(None),
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked_unattributed(
                            CurveOperation2::NativeTopology,
                            reason,
                        ));
                    }
                }
            }
            let contour =
                boundary.native_contour_from_segments(segments, crate::FillRule::NonZero, policy);
            contour.validate_connections(policy).map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::NativeTopology,
                    crate::CurveFamily2::Line,
                    cause,
                )
            })?;
            Ok(Some(contour))
        }
        let policy = crate::policy::principal_context();
        self.replay_ownership(CurveOperation2::NativeTopology, &policy)?;
        let Some(material) = contour(self.material(), &policy)? else {
            return Ok(None);
        };
        let Some(holes) = self
            .holes()
            .iter()
            .map(|boundary| contour(boundary, &policy))
            .collect::<ExactCurveResult<Option<Vec<_>>>>()?
        else {
            return Ok(None);
        };
        Ok(Some((material, holes)))
    }
}
