//! Inline storage and validated replay for empty and connected interval sets.
#[cfg(feature = "fixed")]
/// Check the Copy bound at compile time and inspect canonical zero and empty sets.
#[test]
fn primitive_carrier_is_copy_without_union_allocation() {
    use hyperinterval::{ExtendedInterval, FixedInterval, IntervalSet2, SignSet};
    /// Fixed-grid carrier used for the compile-time Copy witness.
    type Set = IntervalSet2<FixedInterval<i32, 30>>;
    /// A type argument satisfies this witness only when copying needs no clone call.
    fn is_copy<T: Copy>() {}
    is_copy::<Set>();
    let empty = Set::empty();
    assert!(empty.is_empty());
    assert!(!empty.is_singleton());
    assert_eq!(empty.signs(), SignSet::Empty);
    assert_eq!(empty.components().len(), 0);
    assert_eq!(Set::from_interval(ExtendedInterval::empty()), empty);
    let point = Set::from_interval(ExtendedInterval::from_finite(
        FixedInterval::point(0).unwrap(),
    ));
    assert!(point.is_singleton());
    assert_eq!(point.signs(), SignSet::Zero);
    let copied = point;
    assert_eq!(copied, point);
}

#[cfg(all(
    feature = "serde",
    any(feature = "fixed", feature = "rational", feature = "float-enclosure")
))]
mod replay {
    //! Replay each connected shape through the same generic bounds as its finite payload.
    use hyperinterval::{ExtendedInterval, FiniteRealInterval, IntervalSet2, SignSet};

    /// Use negative and positive singleton bounds to check both ray directions.
    /// Even a well-ordered pair needs a backend that supports split construction.
    fn connected<I>(negative: I, positive: I)
    where
        I: FiniteRealInterval
            + serde::Serialize
            + serde::de::DeserializeOwned
            + Eq
            + core::fmt::Debug
            + Clone,
    {
        let below = ExtendedInterval::below(negative.clone()).unwrap();
        let above = ExtendedInterval::above(positive).unwrap();
        let pair = serde_json::json!({"Two": [&below, &above]});
        assert!(serde_json::from_value::<IntervalSet2<I>>(pair).is_err());
        for (interval, signs) in [
            (ExtendedInterval::empty(), SignSet::Empty),
            (ExtendedInterval::entire(), SignSet::Mixed),
            (ExtendedInterval::from_finite(negative), SignSet::Negative),
            (below, SignSet::Negative),
            (above, SignSet::Positive),
        ] {
            let set = IntervalSet2::from_interval(interval);
            let wire = serde_json::to_vec(&set).unwrap();
            let restored: IntervalSet2<I> = serde_json::from_slice(&wire).unwrap();
            assert_eq!(restored, set);
            assert_eq!(restored.signs(), signs);
            assert_eq!(serde_json::to_vec(&restored).unwrap(), wire);
        }
    }

    #[cfg(feature = "fixed")]
    /// Preserve quarter units, collapse nested empties and reject malformed endpoint pairs.
    #[test]
    fn fixed_checks_the_receiving_grid_and_ray_bounds() {
        use hyperinterval::FixedInterval;
        /// Signed raw numerators with two fractional bits.
        type Grid = FixedInterval<i32, 2>;
        connected(Grid::point(-1).unwrap(), Grid::point(3).unwrap());
        let decode = serde_json::from_str::<IntervalSet2<Grid>>;
        assert_eq!(
            decode(r#"{"One":{"Finite":null}}"#).unwrap(),
            IntervalSet2::empty()
        );
        assert_eq!(
            decode(r#"{"One":{"Finite":[-1,3]}}"#).unwrap().components(),
            &[ExtendedInterval::from_finite(Grid::new(-1, 3).unwrap())]
        );
        for wire in [
            r#"{"One":{"Below":[1,2]}}"#,
            r#"{"One":{"Above":null}}"#,
            r#"{"One":{"Finite":[3,1]}}"#,
        ] {
            assert!(decode(wire).is_err());
        }
    }

    #[cfg(feature = "rational")]
    /// Keep the exact rational endpoints of both rays.
    #[test]
    fn rational_connected_shapes() {
        use hyperinterval::RationalInterval;
        connected(
            RationalInterval::point((-1).into()),
            RationalInterval::point(3.into()),
        );
    }

    #[cfg(feature = "float-enclosure")]
    /// Require target qualification for finite IEEE payloads at both receiving widths.
    #[test]
    fn ieee_connected_shapes() {
        use hyperinterval::{F32Enclosure, F64Enclosure};
        if !F32Enclosure::backend_supported() {
            assert!(!F64Enclosure::backend_supported());
            let finite = r#"{"One":{"Finite":[0,0]}}"#;
            assert!(serde_json::from_str::<IntervalSet2<F32Enclosure>>(finite).is_err());
            assert!(serde_json::from_str::<IntervalSet2<F64Enclosure>>(finite).is_err());
            return;
        }
        connected(
            F32Enclosure::point(-0.25).unwrap(),
            F32Enclosure::point(0.75).unwrap(),
        );
        connected(
            F64Enclosure::point(-0.25).unwrap(),
            F64Enclosure::point(0.75).unwrap(),
        );
    }
}
