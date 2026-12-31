//! Complete native images of retained curves, without changing their authority.

use std::borrow::Cow;

use crate::bezier_region::represented_native_subcurve;
use crate::{
    Classification, Curve2, CurveContext, CurveGeometry2, CurveOperation2, ExactCurveError,
    ExactCurveResult, Segment2, UncertaintyReason,
};

/// A complete oriented native image, borrowing the curve that proves it.
///
/// The image may use a different parameter chart. A retained Bezier restriction
/// uses the exact affine change from its selected endpoints to `[0, 1]`; a line
/// or circular arc may use its own native chart. The original parameters and
/// selected roots remain available from [`Self::source`]. This is an exact
/// image proof, not a simplicity certificate or a replacement for source history.
/// It does not certify the intent of an earlier approximate construction.
#[derive(Clone, Debug)]
pub struct CurveNativeImage2<'a> {
    /// Curve supplying the selected domain and source parameter correspondence.
    source: &'a Curve2,
    /// Borrowed stored geometry or an owned, exactly recovered oriented image.
    geometry: Cow<'a, CurveGeometry2>,
}

impl<'a> CurveNativeImage2<'a> {
    /// Borrows the original curve, including its parameter and root evidence.
    pub const fn source(&self) -> &'a Curve2 {
        self.source
    }

    /// Borrows native geometry covering the complete source in traversal order.
    pub fn geometry(&self) -> &CurveGeometry2 {
        &self.geometry
    }

    /// Move recovered geometry or clone a borrowed carrier. Keep the source
    /// separately if later operations need its chart or selected roots.
    pub fn into_geometry(self) -> CurveGeometry2 {
        self.geometry.into_owned()
    }
}

impl Curve2 {
    /// Proves a complete native image without replacing selected-root authority.
    ///
    /// Stored native geometry is borrowed directly. Other curves first reuse
    /// [`Self::native_segment`], preserving its line/arc traversal proof. A
    /// retained single Bezier span can also supply its exact native subcurve
    /// when its endpoints have represented scalar views. Selected quadratic
    /// roots replay their defining polynomial and isolator; no approximation
    /// or persistent root-cache mutation is used. A restriction of one native
    /// circular arc can span several rational charts of that arc.
    ///
    /// A nonlinear or nonmonotone Bezier keeps its entire parameterized image,
    /// including any interior turns. A multi-span spline needs a separate
    /// whole-image proof. Unsupported views and unresolved proof work remain typed;
    /// the query is strict even inside an approximate ambient scope.
    /// A denied or cancelled work scope blocks even a stored image. The
    /// boundary checks consume no work units. Recovery can require refinement.
    pub fn native_image(&self) -> ExactCurveResult<CurveNativeImage2<'_>> {
        self.native_view_with_work(|policy| {
            let geometry = match self.geometry() {
                Some(stored) => Cow::Borrowed(stored),
                None => Cow::Owned(self.recover_native_geometry(policy)?),
            };
            Ok(CurveNativeImage2 {
                source: self,
                geometry,
            })
        })
    }

    /// Recover an owned image in a strict pass. Only a missing segment
    /// proof permits trying a Bezier span. Preserve all other diagnostics.
    fn recover_native_geometry(&self, policy: &CurveContext) -> ExactCurveResult<CurveGeometry2> {
        match self.native_segment() {
            Ok(image) => {
                return Ok(match image.into_segment() {
                    Segment2::Line(line) => CurveGeometry2::Line(line),
                    Segment2::Arc(arc) => CurveGeometry2::CircularArc(arc),
                });
            }
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::Unsupported => {}
            Err(error) => return Err(error),
        }
        let fragment = if let Some(fragment) = self.retained_fragment() {
            fragment
        } else if let Some(spans) =
            self.restricted_source_spans(policy, CurveOperation2::NativeTopology)?
        {
            let [span] = spans else {
                return Err(self.native_image_blocker(UncertaintyReason::Unsupported));
            };
            &span.fragment
        } else {
            return Err(self.native_image_blocker(UncertaintyReason::Unsupported));
        };
        match represented_native_subcurve(fragment, policy).map_err(|cause| {
            ExactCurveError::invalid(CurveOperation2::NativeTopology, self.family(), cause)
        })? {
            Classification::Decided(Some(curve)) => Ok(CurveGeometry2::from_bezier(curve)),
            Classification::Decided(None) => {
                Err(self.native_image_blocker(UncertaintyReason::Unsupported))
            }
            Classification::Uncertain(reason) => Err(self.native_image_blocker(reason)),
        }
    }

    /// Attribute a missing or undecided image certificate to this curve family.
    pub(super) fn native_image_blocker(&self, reason: UncertaintyReason) -> ExactCurveError {
        ExactCurveError::blocked(CurveOperation2::NativeTopology, self.family(), reason)
    }

    /// Run a strict native proof. Only an active work scope needs the
    /// operation and family for a possible denial. A nested scope inside
    /// the proof owns its own receipt and cannot outlive the callback.
    #[inline]
    pub(super) fn native_view_with_work<T>(
        &self,
        prove: impl FnOnce(&CurveContext) -> ExactCurveResult<T>,
    ) -> ExactCurveResult<T> {
        let evaluate = || prove(&CurveContext::STRICT);
        if hypersolve::work_budget::is_active() {
            crate::curve::curve_operation_with_work(
                CurveOperation2::NativeTopology,
                Some(self.family()),
                evaluate,
            )
        } else {
            evaluate()
        }
    }
}
