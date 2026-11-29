//! Select Criterion or a fixed positive sample count for the QR benchmark.
use std::{ffi::OsStr, num::NonZeroUsize};

/// An absent override uses Criterion. A supplied value must fit a nonzero native count.
pub fn manual_iterations(value: Option<&OsStr>) -> Result<Option<NonZeroUsize>, &'static str> {
    value
        .map(|text| {
            text.to_str()
                .and_then(|text| text.parse().ok())
                .ok_or("QR_EVOLUTION_ITERATIONS must be a positive integer that fits usize")
        })
        .transpose()
}
