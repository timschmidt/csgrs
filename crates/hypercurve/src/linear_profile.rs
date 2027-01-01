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
    /// Returns `None` if a fragment lacks a directed line certificate,
    /// including when its image is straight but its traversal reverses.
    /// Unresolved predicates and resource failures block the query. A fresh
    /// call can retry after cancellation or a refused segment or hole table.
    /// No coordinate passes through a finite projection.
    pub fn linear_contours(&self) -> ExactCurveResult<Option<(Contour2, Vec<Contour2>)>> {
        /// Recover the exact line image of each fragment and replay their cyclic junctions.
        fn contour(
            boundary: &CurveRegionBoundaryLoop2,
            policy: &crate::CurveContext,
        ) -> ExactCurveResult<Option<Contour2>> {
            let mut segments = ExactCurveError::decided(
                CurveOperation2::NativeTopology,
                crate::policy::classification_after_work(crate::storage::workspace(boundary.len())),
            )?;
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
        let operation = CurveOperation2::NativeTopology;
        crate::curve::curve_operation_with_work(operation, None, || {
            let policy = crate::policy::principal_context();
            self.replay_ownership(operation, &policy)?;
            let Some(material) = contour(self.material(), &policy)? else {
                return Ok(None);
            };
            let mut holes = ExactCurveError::decided(
                operation,
                crate::policy::classification_after_work(crate::storage::workspace(
                    self.holes().len(),
                )),
            )?;
            for boundary in self.holes() {
                let Some(hole) = contour(boundary, &policy)? else {
                    return Ok(None);
                };
                holes.push(hole);
            }
            Ok(Some((material, holes)))
        })
    }
}
