//! A miniature coverage input with production code on both sides of test items.

/// This hit precedes the first test module.
fn before() {}

#[cfg(all(
    any(feature = "a", feature = "b"),
    test
))]
/// Rustdoc between the attribute and the module previously confused the gate.
mod checks {
    /// An isolated string delimiter must not end the test module.
    fn test_body() { let _ = r#"}"#; }
}

/// This reachable definition follows the test module.
fn after() {}

#[cfg(any(test, feature = "production"))]
/// This module may be compiled in ordinary builds.
mod conditional {
    /// A hit under the production feature counts.
    fn ordinary() {}
}

/// A test-only module ends on the same line where production begins.
#[cfg(test)]
mod only_tests {} #[doc = "Production on a mixed source line."] fn shares_line() {}
