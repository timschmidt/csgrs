//! Independent integer containment oracle for the disk and capsule board fuzz targets.

use hyperpath::ClearanceStatus;

/// Decode two adjacent signed bytes from the target's length-checked input.
pub(super) fn coordinates(data: &[u8], offset: usize) -> [i64; 2] {
    [data[offset], data[offset + 1]].map(|byte| i64::from(byte as i8))
}

/// Minimize the squared distance to the spine over its closed parameter interval.
/// Coincident spine endpoints define a disk. Compare four times the minimum to
/// the squared remaining diameter by clearing the positive interior denominator.
/// An endpoint or pad center may touch the eroded capsule. A negative
/// remaining diameter always fails, even when its square would pass.
/// Signed bytes give coordinate differences at most 255 in magnitude.
/// Squared lengths and absolute dot products are at most 130050.
/// With remaining diameters below 256 in magnitude, even four times
/// a squared dot product fits in i64.
pub(super) fn expected_status(
    start: [i64; 2],
    end: [i64; 2],
    centers: impl IntoIterator<Item = [i64; 2]>,
    remaining_diameter: i64,
) -> ClearanceStatus {
    let dx = end[0] - start[0];
    let dy = end[1] - start[1];
    let length_squared = dx * dx + dy * dy;
    let limit = remaining_diameter * remaining_diameter;
    let inside = remaining_diameter >= 0
        && centers.into_iter().all(|[x, y]| {
            let x0 = x - start[0];
            let y0 = y - start[1];
            let projection = x0 * dx + y0 * dy;
            if projection <= 0 {
                4 * (x0 * x0 + y0 * y0) <= limit
            } else if projection >= length_squared {
                let x1 = x - end[0];
                let y1 = y - end[1];
                4 * (x1 * x1 + y1 * y1) <= limit
            } else {
                (4 * (x0 * x0 + y0 * y0) - limit) * length_squared <= 4 * projection * projection
            }
        });
    if inside {
        ClearanceStatus::CertifiedClear
    } else {
        ClearanceStatus::ClearanceViolation
    }
}
