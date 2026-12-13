/// Arrange per-thread cleanup for the native MPFR operations used by these fixtures.
#[path = "../../../hyperreal/tests/support/mpfr.rs"]
mod mpfr_cache;
/// Convert exact rationals to outward binary32 and binary64 endpoint bits.
#[path = "float_oracle.rs"]
mod oracle;
/// Compare interval products and quotients against all four exact endpoint pairs.
#[path = "float_range_oracle.rs"]
mod ranges;
/// Check directed square roots, including neighbor tightness and canonical zero.
#[path = "primitive_sqrt_oracle.rs"]
mod root_oracle;
