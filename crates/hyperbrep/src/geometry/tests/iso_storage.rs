//! Exercise cold, warm and refused tensor contractions in both parameter directions.

use super::*;
use crate::reservation::with_refused_reservation;
use SurfaceIsoAxis::{U, V};

/// Product weights `(i+1)` times `[1, 2, 1]` make the image z = xy.
/// The spline has two quadratic spans meeting at the middle column.
fn product_patch(spline: bool) -> Surface {
    product_patch_with_break(spline.then_some(4))
}

/// Choose a double interior u knot between 2 and 6, or a single
/// quartic Bézier span when there is no knot vector.
fn product_patch_with_break(interior: Option<i32>) -> Surface {
    let points = (0..3)
        .map(|j| (0..5).map(|i| p(i, j, i * j)).collect())
        .collect();
    let weights = [1, 2, 1]
        .map(|w| (1..=5).map(|n| r(w * n)).collect())
        .into();
    if let Some(k) = interior {
        Surface::nurbs(
            2,
            2,
            points,
            weights,
            [2, 2, 2, k, k, 6, 6, 6].map(r).into(),
            [-3, -3, -3, 5, 5, 5].map(r).into(),
        )
        .unwrap()
    } else {
        Surface::rational_bezier(points, weights).unwrap()
    }
}

/// Deny a specific reservation and require the original numeric diagnosis.
fn exhausted<T, R>(skip: usize, run: impl FnOnce() -> GeometryResult<R>) {
    assert_eq!(
        with_refused_reservation::<T, _>(skip, run).err(),
        Some(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    );
}

/// Refusing the grid or any row must leave the cache empty. Once the
/// complete grid exists, an output refusal must leave that grid intact.
#[test]
fn iso_storage_cache() {
    for spline in [false, true] {
        let surface = product_patch(spline);
        let grid = || match &surface.data.geometry {
            SurfaceGeometry::RationalBezier(s) => s.homogeneous_controls.get(),
            SurfaceGeometry::Nurbs(s) => s.homogeneous_controls.get(),
            _ => unreachable!(),
        };
        let run = || surface.iso_curve(U, &r(1));
        exhausted::<Vec<HomogeneousPoint3>, _>(0, run);
        for row in 0..3 {
            exhausted::<HomogeneousPoint3, _>(row, run);
            assert!(grid().is_none());
        }
        exhausted::<Point3, _>(0, run);
        let cached = grid().unwrap();
        exhausted::<Real, _>(0, run);
        run().unwrap();
        assert!(std::ptr::eq(cached, grid().unwrap()));
    }
}

/// Both charts reject an out-of-range constant before any grid is
/// published. A nontensor surface keeps its own subdivision diagnosis.
#[test]
fn iso_storage_domain() {
    for spline in [false, true] {
        let surface = product_patch(spline);
        for axis in [U, V] {
            for outside in [-4, 7] {
                assert_eq!(
                    surface.iso_curve(axis, &r(outside)).unwrap_err(),
                    GeometryError::ParameterOutsideDomain
                );
            }
        }
        match &surface.data.geometry {
            SurfaceGeometry::RationalBezier(s) => assert!(s.homogeneous_controls.get().is_none()),
            SurfaceGeometry::Nurbs(s) => assert!(s.homogeneous_controls.get().is_none()),
            _ => unreachable!(),
        }
    }
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    assert_eq!(
        plane.iso_curve(U, &r(0)).unwrap_err(),
        GeometryError::UnsupportedSubdivision
    );
}

/// Retry after a denied contraction, projection or knot copy. At v's
/// midpoint the weighted ordinates give y=1 with weight factor 3/2.
/// At u's midpoint the quartic has x=7/3 and the spline has x=2.
#[test]
fn iso_storage_contraction() {
    for spline in [false, true] {
        let surface = product_patch(spline);
        for axis in [U, V] {
            let constant = if !spline {
                q(1, 2)
            } else if axis == U {
                r(1)
            } else {
                r(4)
            };
            let run = || surface.iso_curve(axis, &constant);
            run().unwrap();
            for i in 0..2 {
                exhausted::<HomogeneousPoint3, _>(i, run);
            }
            exhausted::<Point3, _>(0, run);
            exhausted::<Real, _>(0, run);
            if spline {
                exhausted::<Real, _>(1, run);
                exhausted::<Vec<HomogeneousPoint3>, _>(0, run);
            }
            let curve = run().unwrap();
            let (points, weights) = if spline {
                let data = curve.nurbs_geometry().unwrap();
                assert_eq!(data.degree, 2);
                if axis == U {
                    assert_eq!(data.knots, [2, 2, 2, 4, 4, 6, 6, 6].map(r));
                } else {
                    assert_eq!(data.knots, [-3, -3, -3, 5, 5, 5].map(r));
                }
                (data.control_points, data.weights)
            } else {
                let data = curve.rational_bezier_geometry().unwrap();
                (data.control_points, data.weights)
            };
            if axis == U {
                assert_eq!(points, [0, 1, 2, 3, 4].map(|i| p(i, 1, i)));
                assert_eq!(weights, [1, 2, 3, 4, 5].map(|n| q(n * 3, 2)));
            } else {
                let x = if spline { r(2) } else { q(7, 3) };
                assert_eq!(
                    points,
                    [0, 1, 2].map(|j| Point3::new(x.clone(), r(j), &x * r(j)))
                );
                assert_eq!(weights, [3, 6, 3].map(r));
            }
            let reversed = curve.reversed().unwrap();
            assert_points_equal(&reversed.start().unwrap(), points.last().unwrap());
            assert_points_equal(&reversed.end().unwrap(), &points[0]);
        }
    }
}

/// Reflect x and reverse the u chart. The double knot moves from 3 to
/// 5 and v is unchanged. Refuse both outer nets, every weight row and
/// each knot copy, then consume the recovered surface as an iso-curve.
#[test]
fn iso_storage_reflected_net() {
    let reflection = Matrix4::affine_nonuniform_scale([r(-1), r(1), r(1)]);
    let metric = TransformMetric::new(&reflection);
    for spline in [false, true] {
        let surface = product_patch_with_break(spline.then_some(3));
        let run = || surface.transformed(&metric, true);
        exhausted::<Vec<Point3>, _>(0, run);
        exhausted::<Vec<Real>, _>(0, run);
        for index in 0..if spline { 5 } else { 3 } {
            exhausted::<Real, _>(index, run);
        }
        let reflected = run().unwrap();
        let (controls, weights) = match &reflected.data.geometry {
            SurfaceGeometry::Nurbs(net) if spline => {
                assert_eq!(net.u_knots, [2, 2, 2, 5, 5, 6, 6, 6].map(r));
                assert_eq!(net.v_knots, [-3, -3, -3, 5, 5, 5].map(r));
                (&net.control_points, &net.weights)
            }
            SurfaceGeometry::RationalBezier(net) if !spline => (&net.control_points, &net.weights),
            _ => panic!("unexpected surface family"),
        };
        for (j, factor) in [1, 2, 1].into_iter().enumerate() {
            assert_eq!(
                controls[j],
                [4, 3, 2, 1, 0].map(|i| p(-i, j as i32, i * j as i32))
            );
            assert_eq!(weights[j], [5, 4, 3, 2, 1].map(|w| r(w * factor)));
        }
        let mid = if spline { r(1) } else { q(1, 2) };
        let curve = reflected.iso_curve(U, &mid).unwrap();
        assert_points_equal(&curve.start().unwrap(), &p(-4, 1, 4));
        assert_points_equal(&curve.end().unwrap(), &p(0, 1, 0));
    }
}

/// Translate a three-control profile across the plane z = 0. Swapping
/// the two net axes exercises each ruling recognizer independently.
fn ruled(spline: bool, columns: bool) -> (Surface, Surface) {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let (n, m) = if columns { (2, 3) } else { (3, 2) };
    let ij = |u, v| if columns { (v, u) } else { (u, v) };
    let points = (0..m)
        .map(|v| {
            (0..n)
                .map(|u| {
                    let (i, j) = ij(u, v);
                    p(i, i * i, 2 * j - 1)
                })
                .collect()
        })
        .collect();
    let weights = (0..m)
        .map(|v| (0..n).map(|u| r(1 + ij(u, v).0)).collect())
        .collect();
    let knots = |n| vec![r(2); n].into_iter().chain(vec![r(6); n]).collect();
    let surface = if spline {
        Surface::nurbs(
            n as usize - 1,
            m as usize - 1,
            points,
            weights,
            knots(n as usize),
            knots(m as usize),
        )
        .unwrap()
    } else {
        Surface::rational_bezier(points, weights).unwrap()
    };
    (plane, surface)
}

/// Profile storage must fail before trying the bilinear or polynomial
/// fallback. A fresh call recovers the complete translated profile.
#[test]
fn iso_storage_profiles() {
    for spline in [false, true] {
        for columns in [false, true] {
            let (plane, surface) = ruled(spline, columns);
            for (a, b) in [(&plane, &surface), (&surface, &plane)] {
                let run = || a.intersect_surface(b);
                exhausted::<Point3, _>(0, run);
                exhausted::<Real, _>(0, run);
                if spline {
                    exhausted::<Real, _>(1, run);
                }
                if columns {
                    // The general graph path needs residuals and two orders per control.
                    exhausted::<Real, _>(1 + usize::from(spline), run);
                    exhausted::<(Ordering, Ordering), _>(0, run);
                }
                // The translated curve owns a second copy of its weights and knots.
                let projected = 1 + usize::from(spline) + usize::from(columns);
                exhausted::<Real, _>(projected, run);
                if spline {
                    exhausted::<Real, _>(projected + 1, run);
                }
                let SurfaceSurfaceIntersection::Curve(section) = run().unwrap() else {
                    panic!()
                };
                assert_points_equal(&section.curve().start().unwrap(), &p(0, 0, 0));
                assert_points_equal(&section.curve().end().unwrap(), &p(2, 4, 0));
            }
        }
    }
}

/// A parallel plane through x=0 retains the first ruling. A rejected
/// sign list or result array must never turn that ruling into separation.
#[test]
fn iso_storage_parallel() {
    let plane = Surface::plane(Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
    for spline in [false, true] {
        let (_, surface) = ruled(spline, true);
        let run = || plane.intersect_surface(&surface);
        exhausted::<Ordering, _>(0, run);
        exhausted::<SurfaceIntersectionCurve, _>(0, run);
        let SurfaceSurfaceIntersection::Curve(section) = run().unwrap() else {
            panic!()
        };
        assert_points_equal(&section.curve().start().unwrap(), &p(0, 0, -1));
        assert_points_equal(&section.curve().end().unwrap(), &p(0, 0, 1));
    }
}

/// Pin the exact rational comparisons for both cold and warm extractions
/// and both operand orders on translated profiles.
#[cfg(feature = "dispatch-trace")]
#[test]
fn iso_storage_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            for spline in [false, true] {
                for axis in [U, V] {
                    let patch = product_patch(spline);
                    let fixed = if !spline {
                        q(1, 2)
                    } else if axis == U {
                        r(1)
                    } else {
                        r(4)
                    };
                    let (plane, surface) = ruled(spline, axis == V);
                    for (a, b) in [(&plane, &surface), (&surface, &plane)] {
                        dispatch_trace::reset();
                        dispatch_trace::with_recording(|| patch.iso_curve(axis, &fixed)).unwrap();
                        let iso = dispatch_trace::take_trace().path_count(
                            "hyperlimit",
                            "compare_reals",
                            "exact-rational",
                        );
                        dispatch_trace::reset();
                        dispatch_trace::with_recording(|| a.intersect_surface(b)).unwrap();
                        let profile = dispatch_trace::take_trace().path_count(
                            "hyperlimit",
                            "compare_reals",
                            "exact-rational",
                        );
                        let expected = match (spline, axis) {
                            (false, U) => (13, 32),
                            (false, V) => (9, 34),
                            (true, U) => (27, 44),
                            (true, V) => (23, 46),
                        };
                        assert_eq!((iso, profile), expected, "{policy:?} {spline} {axis:?}");
                    }
                }
            }
        })
        .certified()
        .unwrap();
    }
}
