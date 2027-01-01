//! Six positive Euclidean distances on fixed integer data. Both retained
//! implementations check the sign and exact square on every call. The
//! one-shot CORE adapter instead delivers a nearest binary64 projection.
//! Keep calls serial as required by the native oracle.

use crate::{
    NativeBenchmarkFixture, metrics,
    planar_benchmark::{check_length, point},
};
use hyperlattice::Point3;
use hyperlimit::{Plane3, point_plane_value};
use hyperreal::Real;
use std::cmp::Ordering;

unsafe extern "C" {
    /// Copy the fixed inputs selected by the operation and retain a positive
    /// squared target. Return null on an invalid selector, ratio or setup failure.
    fn ec_benchmark_distance_new(
        operation: i32,
        numerator: i32,
        denominator: i32,
    ) -> *mut NativeBenchmarkFixture;
}

/// Native selectors for the fixed point queries. All lines, segments and
/// planes have nonzero directions or normals.
#[derive(Clone, Copy)]
#[repr(i32)]
enum Support {
    /// Infinite line through the origin and (13,2).
    Line2 = 0,
    /// Closed segment on the same support.
    Segment2 = 1,
    /// Origin in three dimensions.
    Point3 = 2,
    /// Infinite line through the origin and (13,2,1).
    Line3 = 3,
    /// Closed segment on the spatial line.
    Segment3 = 4,
    /// Plane z = 0 with unsigned distance.
    Plane3 = 5,
}

/// A fixed query with independent exact and rounded expectations. Obtain
/// one by its checked catalog ID. Preparation retains only the operands
/// needed for that case. Failed observations abort the measurement.
#[derive(Clone, Copy)]
pub struct DistanceBenchmark {
    /// Select the native support and the matching Rust operation.
    support: Support,
    /// Numerator of the positive squared length.
    numerator: i32,
    /// Positive divisor for the squared length.
    denominator: i32,
    /// Nearest binary64 length, verified against the rounding cell in tests.
    projection: f64,
}

/// Lift a Cartesian integer triple without rounding.
pub(crate) fn p3(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// The closest point for each fixed segment lies strictly inside it.
/// Require both certified comparisons before using perpendicular distance.
/// A changed fixture that selects an endpoint must fail this workload.
fn require_interior(projection: Real, extent: impl FnOnce() -> Real) {
    let floor = Real::DEFAULT_COMPARISON_FLOOR;
    assert_eq!(
        projection
            .certified_cmp_until(&Real::zero(), floor)
            .ordering(),
        Some(Ordering::Greater)
    );
    assert_eq!(
        projection.certified_cmp_until(&extent(), floor).ordering(),
        Some(Ordering::Less)
    );
}

impl DistanceBenchmark {
    /// Resolve only checked workloads. For the line and segment pairs,
    /// the projection numerators are 73 and 71. Subtracting the squared
    /// parallel component gives 298 − 73²/173 and 302 − 71²/174.
    pub fn from_id(id: &str) -> Option<Self> {
        let support = match id {
            "geometry2.line_point_distance.checked" => Support::Line2,
            "geometry2.segment_point_distance.checked" => Support::Segment2,
            "geometry3.point_distance.checked" => Support::Point3,
            "geometry3.line_point_distance.checked" => Support::Line3,
            "geometry3.segment_point_distance.checked" => Support::Segment3,
            "geometry3.plane_point_distance.checked" => Support::Plane3,
            _ => return None,
        };
        let (numerator, denominator, projection) = match support {
            Support::Line2 | Support::Segment2 => (46225, 173, 16.34614730729867),
            Support::Point3 => (169, 1, 13.0),
            Support::Line3 | Support::Segment3 => (47507, 174, 16.52358119876511),
            Support::Plane3 => (144, 1, 12.0),
        };
        Some(Self {
            support,
            numerator,
            denominator,
            projection,
        })
    }

    /// Transfer ownership of a non-null fixture to [`crate::PreparedBenchmark`].
    pub(super) fn native(self) -> *mut NativeBenchmarkFixture {
        // SAFETY: the call takes only integers and returns a fresh handle or null.
        unsafe { ec_benchmark_distance_new(self.support as i32, self.numerator, self.denominator) }
    }

    /// Invoke the one-shot adapter including support construction. Panic on
    /// refusal or a different rounded value. This cannot certify the exact root.
    pub fn oracle(self) -> f64 {
        let value = match self.support {
            Support::Line2 => metrics::line2_point_distance_projection([0, 0, 13, 2, 3, 17]),
            Support::Segment2 => metrics::segment2_point_distance_projection([0, 0, 13, 2, 3, 17]),
            Support::Point3 => metrics::point3_distance_projection([0, 0, 0, 3, 4, 12]),
            Support::Line3 => {
                metrics::line3_point_distance_projection([0, 0, 0, 13, 2, 1, 3, 17, -2])
            }
            Support::Segment3 => {
                metrics::segment3_point_distance_projection([0, 0, 0, 13, 2, 1, 3, 17, -2])
            }
            Support::Plane3 => {
                metrics::plane3_point_distance_projection([0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, 12])
            }
        }
        .unwrap();
        assert_eq!(value, self.projection);
        value
    }

    /// Retain the operands and rational target before timing or counting
    /// operation allocations. Each call constructs and verifies the positive
    /// length. A refused division, unresolved sign or mismatch panics.
    pub fn hyper_runner(self) -> impl Fn() -> Real {
        let squared = (Real::from(self.numerator) / Real::from(self.denominator)).unwrap();
        let support = self.support;
        let run: Box<dyn Fn() -> Real> = match support {
            Support::Line2 | Support::Segment2 => {
                let (a, b, q) = (point(0, 0), point(13, 2), point(3, 17));
                Box::new(move || {
                    let direction = &b - &a;
                    let offset = &q - &a;
                    if matches!(support, Support::Segment2) {
                        require_interior(direction.dot(&offset), || direction.norm_squared());
                    }
                    (direction.wedge(&offset).abs() / direction.magnitude().unwrap()).unwrap()
                })
            }
            Support::Point3 => {
                let (a, q) = (p3(0, 0, 0), p3(3, 4, 12));
                Box::new(move || (&a - &q).magnitude().unwrap())
            }
            Support::Line3 | Support::Segment3 => {
                let (a, b, q) = (p3(0, 0, 0), p3(13, 2, 1), p3(3, 17, -2));
                Box::new(move || {
                    let direction = &b - &a;
                    let offset = &q - &a;
                    if matches!(support, Support::Segment3) {
                        require_interior(direction.dot(&offset), || direction.norm_squared());
                    }
                    (direction.cross(&offset).magnitude().unwrap() / direction.magnitude().unwrap())
                        .unwrap()
                })
            }
            Support::Plane3 => {
                let plane = Plane3 {
                    normal: p3(0, 0, 1),
                    offset: Real::zero(),
                };
                let q = p3(3, 4, 12);
                Box::new(move || {
                    (point_plane_value(&plane, &q).abs()
                        / plane.normal.to_vector().magnitude().unwrap())
                    .unwrap()
                })
            }
        };
        move || {
            let length = run();
            check_length(&length, 0, squared.clone());
            length
        }
    }
}

#[cfg(test)]
mod tests {
    //! Independent rounding cells, deliberate wrong targets and repeated observations.
    use super::*;
    use crate::{COMPARABLE_OPERATION_IDS, PreparedBenchmark};
    use std::panic::catch_unwind;
    use std::ptr::NonNull;

    /// All six distances are strictly inside the binades starting at 8 or
    /// 16. Square the two neighboring midpoints using integer arithmetic
    /// to prove the proposed binary64 value without a floating square root.
    fn check_rounding_cell(query: DistanceBenchmark) {
        let value = query.projection;
        assert!((8.0 < value && value < 16.0) || (16.0 < value && value < 32.0));
        let bits = value.to_bits();
        let significand = u128::from((bits & ((1 << 52) - 1)) | (1 << 52));
        let shift = 53 - ((bits >> 52) - 1023);
        let target = (query.numerator as u128) << (2 * shift);
        let lower = (2 * significand - 1).pow(2) * query.denominator as u128;
        let upper = (2 * significand + 1).pow(2) * query.denominator as u128;
        assert!(lower < target && target < upper);
    }

    /// Check every caller twice. A one-ulp projection change or wrong
    /// numerator must fail even after successful calls with correct inputs.
    #[test]
    fn each_distance_requires_its_own_answer() {
        let mut count = 0;
        for &id in COMPARABLE_OPERATION_IDS {
            let Some(query) = DistanceBenchmark::from_id(id) else {
                continue;
            };
            count += 1;
            check_rounding_cell(query);
            let run = query.hyper_runner();
            let mut native = PreparedBenchmark::new(id).unwrap();
            for _ in 0..2 {
                query.oracle();
                run();
                native.run_iterations(2).unwrap();
            }
            let old = id.strip_suffix(".checked").unwrap();
            assert!(PreparedBenchmark::new(old).is_err());
            #[cfg(feature = "memory-profile")]
            {
                assert!(crate::HyperMemoryOperation::new(old).is_err());
                crate::HyperMemoryOperation::new(id)
                    .unwrap()
                    .run_iterations(2);
            }
            let wrong = DistanceBenchmark {
                numerator: query.numerator + 1,
                projection: query.projection.next_up(),
                ..query
            };
            assert!(catch_unwind(|| wrong.oracle()).is_err(), "{id}");
            assert!(catch_unwind(|| wrong.hyper_runner()()).is_err(), "{id}");
            let mut bad = PreparedBenchmark {
                native: NonNull::new(wrong.native()).unwrap(),
                _not_send_or_sync: std::marker::PhantomData,
            };
            bad.run_iterations(0).unwrap();
            assert_eq!(bad.run_iterations(2).unwrap_err().status, -2, "{id}");
        }
        assert_eq!(count, 6);
    }

    /// Refuse unknown selectors and invalid squared targets before CORE divides.
    #[test]
    fn invalid_native_requests_do_not_create_handles() {
        for (op, n, d) in [
            (-1, 1, 1),
            (6, 1, 1),
            (0, 0, 1),
            (1, -1, 1),
            (2, 1, 0),
            (5, 1, -1),
        ] {
            // SAFETY: the ABI takes only integers, including malformed values.
            assert!(unsafe { ec_benchmark_distance_new(op, n, d) }.is_null());
        }
    }

    /// Orthogonal projection onto either endpoint or beyond it would
    /// change the workload. Never silently switch to point distance.
    #[test]
    fn segment_foot_must_be_strictly_interior() {
        for dot in [-1, 0, 173, 174] {
            assert!(catch_unwind(|| require_interior(dot.into(), || 173.into())).is_err());
        }
        require_interior(73.into(), || 173.into());
    }
}
