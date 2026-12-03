include!("mxcsr_mode.rs");

/// Run the interval witnesses and caller in the same hardware mode.
fn with_mxcsr<T>(mode: u32, work: impl FnOnce() -> T) -> T {
    in_mxcsr_mode(mode, || {
        #[cfg(feature = "float-proposal")]
        {
            let a = std::hint::black_box(f64::from_bits(1));
            let b = std::hint::black_box(f32::from_bits(1));
            let p = hyperinterval::F64ProposalInterval::point(a).unwrap();
            let q = hyperinterval::F32ProposalInterval::point(b).unwrap();
            assert_eq!(p.estimates().unwrap().0.to_bits(), 1);
            assert_eq!(q.estimates().unwrap().0.to_bits(), 1);
            assert_eq!(p.neg().estimates().unwrap().1.to_bits(), (1_u64 << 63) | 1);
            assert_eq!(q.neg().estimates().unwrap().1.to_bits(), (1_u32 << 31) | 1);
            #[cfg(feature = "serde")]
            {
                let bits = b"[1,1]";
                assert_eq!(serde_json::to_vec(&p).unwrap(), bits);
                assert_eq!(serde_json::to_vec(&q).unwrap(), bits);
                assert_eq!(
                    serde_json::from_slice::<hyperinterval::F64ProposalInterval>(bits).unwrap(),
                    p
                );
                assert_eq!(
                    serde_json::from_slice::<hyperinterval::F32ProposalInterval>(bits).unwrap(),
                    q
                );
            }
            assert_ne!(p, hyperinterval::F64ProposalInterval::point(0.0).unwrap());
            assert_ne!(q, hyperinterval::F32ProposalInterval::point(0.0).unwrap());
            assert_eq!(
                hyperinterval::F64ProposalInterval::new(a, 0.0),
                Err(hyperinterval::IntervalError::ReversedEndpoints)
            );
            assert_eq!(
                hyperinterval::F64ProposalInterval::new(0.0, -a),
                Err(hyperinterval::IntervalError::ReversedEndpoints)
            );
        }
        std::hint::black_box(work)()
    })
}
