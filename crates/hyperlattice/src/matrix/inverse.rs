//! Inversion of fixed-size matrices over exact real scalars.
//!
//! [`crate::Matrix3::inverse`] and [`crate::Matrix4::inverse`] select
//! structured formulas or cofactor arithmetic in [`crate::matrix::core`].
//! A rational aggregate can return a complete inverse or a singularity
//! error. If it declines the input, the cofactor path can still use
//! symbolic entries and share the determinant reciprocal.
//!
//! [`crate::Matrix3::inverse_checked`] and [`crate::Matrix4::inverse_checked`]
//! guard the divisors used by the selected formula. A missing nonzero
//! proof can stop that formula even when native scalar inversion would
//! succeed. The signal-aware methods document where each schedule
//! attaches cancellation. None enforces a total work limit.
