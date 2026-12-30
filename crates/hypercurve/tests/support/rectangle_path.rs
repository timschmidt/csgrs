//! Exact rectangle used in the region benchmark and storage refusal tests.

use hypercurve::{Curve2, CurveError, CurvePath2, LineSeg2, Point2};
use std::error::Error;

/// Build the counterclockwise boundary for increasing bounds. Each
/// corner belongs to two edges. Propagate storage, segment and path
/// failures before the caller starts any measurements.
pub(crate) fn rectangle_path(
    min_x: i32,
    min_y: i32,
    max_x: i32,
    max_y: i32,
) -> Result<CurvePath2, Box<dyn Error>> {
    let corner = |x: i32, y: i32| Point2::try_from([x.into(), y.into()]);
    let points = [
        corner(min_x, min_y)?,
        corner(max_x, min_y)?,
        corner(max_x, max_y)?,
        corner(min_x, max_y)?,
    ];
    let mut edges = Vec::new();
    edges
        .try_reserve_exact(points.len())
        .map_err(|_| CurveError::StorageUnavailable)?;
    for index in 0..points.len() {
        let line = LineSeg2::try_new(
            points[index].clone(),
            points[(index + 1) % points.len()].clone(),
        )?;
        edges.push(Curve2::try_from(line)?);
    }
    Ok(CurvePath2::try_new(edges)?)
}
