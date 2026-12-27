//! Conservative spatial filtering of exact topology contacts and merged incidences.
use super::{
    ContactPointIndex, CurveOperation2, ExactCurveError, UncertaintyReason, exact_contact_point_box,
};
use crate::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Curve2, CurveGeometry2, CurveParameterRange2, CurvePoint2, Point2,
    PredicatePolicy, RationalBezier2, Real, evaluate_under,
};

/// Enumerate 70 distinct finite bit patterns around binade edges, signed zeros and subnormals.
fn endpoints() -> Vec<f64> {
    let mut values = vec![-f64::MAX, -1.0, -0.0, 0.0, 1.0, f64::MAX];
    for exponent in [-1022, -1000, -600, -54, -53, 0, 53, 600, 1000, 1023] {
        let power = f64::from_bits(((1023 + exponent) as u64) << 52);
        for value in [power.next_down(), power, power.next_up()] {
            values.extend([value, -value]);
        }
    }
    for bits in [1, 2, 3, (1_u64 << 52) - 1] {
        let value = f64::from_bits(bits);
        values.extend([value, -value]);
    }
    values.sort_by(f64::total_cmp);
    values.dedup_by(|a, b| a.to_bits() == b.to_bits());
    values
}

/// Compare ordered keys against numerical order for every pair, including both infinities and
/// equal signed zeros.
#[test]
fn contact_index_keys_follow_mathematical_endpoint_order() {
    let mut values = endpoints();
    values.extend([f64::NEG_INFINITY, f64::INFINITY]);
    for &a in &values {
        for &b in &values {
            assert_eq!(
                ContactPointIndex::key(a).cmp(&ContactPointIndex::key(b)),
                a.partial_cmp(&b).unwrap(),
                "{a:?}, {b:?}",
            );
        }
    }
}

/// Check closed overlaps against direct endpoint comparisons for 2,486 boxes, inherited bounds
/// and an always-eligible unboxed contact.
#[test]
fn contact_index_matches_independent_box_overlap_at_float_extremes() {
    let values = endpoints();
    let queries: Vec<_> = values
        .iter()
        .map(|&x| CurvePoint2::from(Point2::new(Real::try_from(x).unwrap(), Real::zero())))
        .collect();
    let mut shared = ContactPointIndex::default();
    let mut boxes = Vec::new();
    for &low in &values {
        for &high in &values {
            if low > high {
                continue;
            }
            let bounds = [low, high, 0.0, 0.0];
            // A contact may inherit any conservative box from its vertex.
            // Supply that box directly so the oracle also covers wide and
            // overflowing intervals independently of a particular producer.
            let mut isolated = ContactPointIndex::default();
            isolated.ensure_vertex(0).unwrap();
            isolated.vertex_boxes[0] = Some(bounds);
            isolated.push(0, None, 0).unwrap();
            isolated.push(1, None, 1).unwrap();
            for (&x, query) in values.iter().zip(&queries) {
                let expected = if low <= x && x <= high {
                    vec![0, 1]
                } else {
                    vec![1]
                };
                assert_eq!(isolated.candidates(Some(query)).unwrap(), Some(expected));
            }
            let index = boxes.len();
            shared.ensure_vertex(index).unwrap();
            shared.vertex_boxes[index] = Some(bounds);
            shared.push(index, None, index).unwrap();
            boxes.push(bounds);
        }
    }
    assert!(shared.max_width.is_infinite());
    let unboxed = boxes.len();
    shared.push(unboxed, None, unboxed).unwrap();
    shared.merge_vertex(unboxed, 0).unwrap();
    assert_eq!(shared.incidences(0), &[0, unboxed]);
    assert!(shared.candidates(None).unwrap().is_none());
    for (&x, query) in values.iter().zip(&queries) {
        let mut expected: Vec<_> = boxes
            .iter()
            .enumerate()
            .filter_map(|(index, bounds)| (bounds[0] <= x && x <= bounds[1]).then_some(index))
            .collect();
        expected.push(unboxed);
        assert_eq!(shared.candidates(Some(query)).unwrap(), Some(expected));
    }
    let above = CurvePoint2::from(pt!(0, 1));
    assert_eq!(
        shared.candidates(Some(&above)).unwrap(),
        Some(vec![unboxed])
    );
    assert_eq!(values.len(), 70);
    assert_eq!(boxes.len(), 2486);
}

/// Start a restricted rational line at the root selected between the lower bound and one. Its
/// x coordinate is the chosen root times the scale.
fn selected_point(
    lower: Real,
    polynomial: &BezierParameterPolynomial,
    scale: &Real,
) -> CurvePoint2 {
    let interval = BezierParameterInterval::try_new(lower, Real::one()).unwrap();
    let parameter = BezierAlgebraicParameter2::try_isolate(polynomial.clone(), interval).unwrap();
    let line = RationalBezier2::try_new(
        vec![pt!(0, 0), Point2::new(scale.clone(), Real::zero())],
        vec![Real::one(); 2],
    )
    .unwrap();
    let range = CurveParameterRange2::try_new(
        BezierParameter2::Algebraic(parameter).into(),
        Real::from(2).into(),
    )
    .unwrap();
    Curve2::try_from_bezier_range(CurveGeometry2::RationalBezier(line), range)
        .unwrap()
        .start()
}

/// Require both isolators of the same quintic root to find every merged incidence under both
/// policies, scale signs, lookup orders and cache states.
#[test]
fn contact_index_retains_identical_selected_points_with_different_isolators() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        evaluate_under(policy, || {
            let ulp = (Real::one() / Real::from(1_u64 << 52)).unwrap();
            let delta = (&ulp / Real::from(4)).unwrap();
            // p'(t) = 5t^4+1 > 0; p(1-2^-53) < 0 < p(1).
            // Both brackets therefore select the same unique real root.
            let polynomial = BezierParameterPolynomial::try_new_power_basis(vec![
                delta - Real::from(2),
                Real::one(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::one(),
            ])
            .unwrap();
            for exponent in [-1000, 0, 1000] {
                let power = f64::from_bits(((1023 + exponent) as u64) << 52);
                for scale in [power, -power] {
                    let scale = Real::try_from(scale).unwrap();
                    for warm in [false, true] {
                        let wide = selected_point(-Real::one() - &ulp, &polynomial, &scale);
                        let narrow = selected_point(
                            Real::one() - (&ulp / Real::from(2)).unwrap(),
                            &polynomial,
                            &scale,
                        );
                        assert!(wide.coordinates().is_none());
                        assert!(narrow.coordinates().is_none());
                        assert!(wide.coincides_with(&narrow).unwrap());
                        if warm {
                            for point in [&wide, &narrow] {
                                assert!(exact_contact_point_box(point).unwrap().is_some());
                                point.bounds().unwrap();
                            }
                        }
                        for (stored, query) in [(&wide, &narrow), (&narrow, &wide)] {
                            let mut index = ContactPointIndex::default();
                            index.push(0, Some(stored), 0).unwrap();
                            index.push(1, None, 0).unwrap();
                            index.push(2, None, 1).unwrap();
                            index.merge_vertex(1, 0).unwrap();
                            assert_eq!(index.incidences(0), &[0, 1, 2]);
                            for point in [query, &query.clone(), query] {
                                assert_eq!(
                                    index.candidates(Some(point)).unwrap(),
                                    Some(vec![0, 1, 2])
                                );
                            }
                        }
                    }
                }
            }
        })
        .certified()
        .expect("all selected-point decisions must be certified");
    }
}

/// Check that exact widths of zero and the largest finite binary64 value retain those search
/// widths.
#[test]
fn contact_index_exact_extreme_widths_keep_range_pruning() {
    // A measured regression rounded MAX to infinity and scanned unrelated
    // negative keys for a query at MAX. All three differences below
    // are exactly MAX, so there is no uncertainty requiring that expansion.
    for bounds in [
        [0.0, f64::MAX, 0.0, 0.0],
        [-f64::MAX, 0.0, 0.0, 0.0],
        [-f64::MAX * 0.5, f64::MAX * 0.5, 0.0, 0.0],
    ] {
        let mut index = ContactPointIndex::default();
        index.ensure_vertex(0).unwrap();
        index.vertex_boxes[0] = Some(bounds);
        index.push(0, None, 0).unwrap();
        assert_eq!(index.max_width, f64::MAX);
    }
    for coordinate in [-f64::MAX, -1.0, -0.0, 0.0, 1.0, f64::MAX] {
        let mut index = ContactPointIndex::default();
        index.ensure_vertex(0).unwrap();
        index.vertex_boxes[0] = Some([coordinate, coordinate, 0.0, 0.0]);
        index.push(0, None, 0).unwrap();
        assert_eq!(index.max_width, 0.0);
    }
}

/// Contact storage belongs to the Boolean operation as a whole.
fn refused() -> ExactCurveError {
    ExactCurveError::blocked_unattributed(
        CurveOperation2::Boolean,
        UncertaintyReason::StorageUnavailable,
    )
}

/// A query with both unboxed and coincident contacts must not lose either
/// class if a candidate buffer is refused. Retrying preserves insertion order.
#[test]
fn contact_index_candidates_require_complete_storage() {
    let point = CurvePoint2::from(pt!(2, 1));
    let mut index = ContactPointIndex::default();
    index.push(0, None, 0).unwrap();
    index.push(1, Some(&point), 1).unwrap();
    for skip in 0..2 {
        assert_eq!(
            crate::storage::with_refused_workspace(1, skip, || index.candidates(Some(&point)))
                .unwrap_err(),
            refused()
        );
    }
    assert_eq!(index.candidates(Some(&point)).unwrap(), Some(vec![0, 1]));
}

/// A refused vertex table cannot publish a contact at a sparse vertex.
#[test]
fn contact_index_reserves_sparse_vertex() {
    let mut index = ContactPointIndex::default();
    assert_eq!(index.ensure_vertex(usize::MAX).unwrap_err(), refused());
    for skip in 0..2 {
        assert_eq!(
            crate::storage::with_refused_workspace(9, skip, || index.push(0, None, 8)).unwrap_err(),
            refused()
        );
        assert!(index.incidences(8).is_empty());
    }
    index.push(0, None, 8).unwrap();
    assert_eq!(index.incidences(8), &[0]);
}

/// Merging two incidence runs must retain their assignments on a refused growth.
#[test]
fn contact_index_merge_reserves_before_moving() {
    let mut index = ContactPointIndex::default();
    for i in 0..9 {
        index.push(i, None, usize::from(i >= 4)).unwrap();
    }
    assert_eq!(
        crate::storage::with_refused_workspace(5, 0, || index.merge_vertex(1, 0)).unwrap_err(),
        refused()
    );
    assert_eq!(index.incidences(0), &[0, 1, 2, 3]);
    assert_eq!(index.incidences(1), &[4, 5, 6, 7, 8]);
    index.merge_vertex(1, 0).unwrap();
    assert_eq!(index.incidences(0), &[0, 1, 2, 3, 4, 5, 6, 7, 8]);
    assert!(index.incidences(1).is_empty());
}

/// Compare each prefix with a direct scan. Repeated abscissas occur
/// across separate runs, with both disjoint and identical ordinates.
/// A missing query position always requests the complete scan.
#[test]
fn contact_index_preserves_each_insertion_prefix() {
    let mut index = ContactPointIndex::default();
    let mut points = Vec::new();
    for i in 0..257 {
        let point =
            (i % 13 != 0).then(|| CurvePoint2::from(pt!((i * 37 % 11) as i32, (i % 3) as i32)));
        index.push(i, point.as_ref(), i).unwrap();
        points.push(point);
        for query in [points[i].as_ref(), points[i / 2].as_ref()] {
            let expected = query.map(|q| {
                points
                    .iter()
                    .enumerate()
                    .filter_map(|(j, p)| p.as_ref().is_none_or(|p| p == q).then_some(j))
                    .collect::<Vec<_>>()
            });
            assert_eq!(index.candidates(query).unwrap(), expected);
        }
    }
}

/// Refuse each membership insertion separately. A failed contact must
/// leave no extra candidate in either the boxed or unboxed path.
#[test]
fn contact_index_membership_retry() {
    let point = CurvePoint2::from(pt!(3, -1));
    for contact in [None, Some(&point)] {
        for skip in 0..3 {
            let mut index = ContactPointIndex::default();
            index.ensure_vertex(0).unwrap();
            assert_eq!(
                crate::storage::with_refused_workspace(1, skip, || index.push(0, contact, 0))
                    .unwrap_err(),
                refused()
            );
            assert!(index.incidences(0).is_empty());
            assert!(index.candidates(Some(&point)).unwrap().unwrap().is_empty());
            index.push(0, contact, 0).unwrap();
            assert_eq!(index.candidates(Some(&point)).unwrap(), Some(vec![0]));
        }
    }
}
