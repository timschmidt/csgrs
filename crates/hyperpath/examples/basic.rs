//! Construct a PCB trace from an exact horizontal segment and check its left offset.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    LinePathSegment, NetId, OffsetSide, PcbTrace, SweptLineSegment, TraceLayer,
    offset_axis_aligned_segment,
};
use hyperreal::Real;

/// Offset the original centerline by two units, then sweep the original at full
/// width one on layer zero. Propagate any segment, offset or width failure.
fn main() -> Result<(), String> {
    let centerline = LinePathSegment::new(
        Point2::new(Real::from(0), Real::from(0)),
        Point2::new(Real::from(10), Real::from(0)),
        PredicatePolicy::STRICT,
    )
    .map_err(|error| format!("segment construction failed: {error:?}"))?;
    let offset = offset_axis_aligned_segment(
        &centerline,
        Real::from(2),
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .map_err(|error| format!("offset failed: {error:?}"))?;
    assert_eq!(offset.segment.start(), &Point2::new(0.into(), 2.into()));

    let swept = SweptLineSegment::new(centerline, Real::from(1), PredicatePolicy::STRICT)
        .map_err(|error| format!("wire sweep failed: {error:?}"))?;
    let _trace = PcbTrace::new(NetId(1), TraceLayer(0), swept, PredicatePolicy::STRICT);
    Ok(())
}
