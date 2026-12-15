//! Finite drawing views; none of these coordinates return to native geometry.

use super::super::{Coord, LineString};

/// Draw the four local half-delta corners, then rotate and translate.
/// This projection does not validate the opposite-side limits.
pub(super) fn trapezoid(
    center: [f64; 2],
    size: [f64; 2],
    delta: [f64; 2],
    angle: f64,
) -> LineString<f64> {
    let [x, y] = size.map(|side| side.abs() / 2.0);
    let [dx, dy] = delta.map(|value| value / 2.0);
    ring(
        vec![
            [-x - dy, y + dx],
            [x + dy, y - dx],
            [x - dy, -y + dx],
            [-x + dy, -y - dx],
        ],
        center,
        angle,
    )
}

/// Clamp the display radius to half the short side. Use the rectangular
/// view when rounding vanishes in binary64. Otherwise reserve four inclusive
/// quarter arcs and one possible closing vertex before drawing any corner.
pub(super) fn rounded(
    center: [f64; 2],
    size: [f64; 2],
    radius: f64,
    angle: f64,
    samples: usize,
) -> Result<LineString<f64>, crate::PcbGeometryUncertainty> {
    let [width, height] = size.map(f64::abs);
    let radius = radius.clamp(0.0, width.min(height) / 2.0);
    if radius <= 0.0 || width == 0.0 || height == 0.0 {
        return Ok(rectangle(center, size, angle));
    }
    let x = width / 2.0;
    let y = height / 2.0;
    let samples = samples.max(4);
    let corners = [
        ([x - radius, -y + radius], -90.0, 0.0),
        ([x - radius, y - radius], 0.0, 90.0),
        ([-x + radius, y - radius], 90.0, 180.0),
        ([-x + radius, -y + radius], 180.0, 270.0),
    ];
    let count = samples
        .checked_add(1)
        .and_then(|steps| steps.checked_mul(corners.len()))
        .and_then(|total| total.checked_add(1));
    let mut points = super::super::primitives::sample_buffer(count, "report-sampling")?;
    let place = placement(center, angle);
    for (corner, start, end) in corners {
        for step in 0..=samples {
            let t = step as f64 / samples as f64;
            let theta = (start + (end - start) * t).to_radians();
            points.push(place([
                corner[0] + radius * theta.cos(),
                corner[1] + radius * theta.sin(),
            ]));
        }
    }
    Ok(close(points))
}

/// Replace each selected display corner with its two setback points.
/// The local mask starts at the top left and proceeds clockwise on screen.
pub(super) fn chamfered(
    center: [f64; 2],
    size: [f64; 2],
    distance: f64,
    corners: [bool; 4],
    angle: f64,
) -> LineString<f64> {
    let [width, height] = size.map(f64::abs);
    let distance = distance.clamp(0.0, width.min(height) / 2.0);
    if distance <= 0.0 || !corners.contains(&true) {
        return rectangle(center, size, angle);
    }
    let x = width / 2.0;
    let y = height / 2.0;
    let [tl, tr, br, bl] = corners;
    let mut points = vec![[if tl { -x + distance } else { -x }, -y]];
    if tr {
        points.extend([[x - distance, -y], [x, -y + distance]]);
    } else {
        points.push([x, -y]);
    }
    if br {
        points.extend([[x, y - distance], [x - distance, y]]);
    } else {
        points.push([x, y]);
    }
    if bl {
        points.extend([[-x + distance, y], [-x, y - distance]]);
    } else {
        points.push([-x, y]);
    }
    if tl {
        points.push([-x, -y + distance]);
    }
    ring(points, center, angle)
}

/// Draw the four signed half-extents. A negative dimension can reverse winding.
fn rectangle(center: [f64; 2], size: [f64; 2], angle: f64) -> LineString<f64> {
    let [x, y] = size.map(|side| side / 2.0);
    ring(vec![[-x, -y], [x, -y], [x, y], [-x, y]], center, angle)
}

/// Place local vertices in order and close the entire finite drawing.
fn ring(points: Vec<[f64; 2]>, center: [f64; 2], angle: f64) -> LineString<f64> {
    close(points.into_iter().map(placement(center, angle)).collect())
}

/// Prepare the binary64 rotation once, followed by translation in board coordinates.
fn placement(center: [f64; 2], angle: f64) -> impl Fn([f64; 2]) -> Coord {
    let angle = angle.to_radians();
    let cosine = angle.cos();
    let sine = angle.sin();
    move |[x, y]| Coord {
        x: center[0] + x * cosine - y * sine,
        y: center[1] + x * sine + y * cosine,
    }
}

/// Repeat the first vertex if necessary. A nonfinite corner invalidates the whole drawing.
fn close(mut points: Vec<Coord>) -> LineString {
    if points.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
        return LineString(vec![]);
    }
    if points.first() != points.last()
        && let Some(first) = points.first().copied()
    {
        points.push(first);
    }
    LineString(points)
}
