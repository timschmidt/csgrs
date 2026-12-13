//! Allocating WebAssembly conformance client for directed dyadic-to-IEEE conversion.
//! The host invokes one export on a qualified backend and checks the case count.
#[path = "../../../tests/support/dyadic_egress_cases.rs"]
mod cases;

/// Check 22 signed rounding cases and six overflow cases at each of binary32
/// and binary64. Each conversion gets a fresh 8,192-bit, 100,000-work-unit
/// budget. Return 56 on completion. Failed assertions or unexpected conversion
/// errors abort the release guest, including nonempty ingress on an unqualified target.
#[unsafe(no_mangle)]
pub extern "C" fn verify_dyadic_egress() -> u32 {
    cases::verify()
}
