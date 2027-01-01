//! Bounded input copies and transactional delivery of decimal oracle results.
//! C++ owns the formatted bytes and lends them only through the callback.
//! The caller takes ownership of the copied text after a successful return.

use super::OracleError;
use std::ffi::{c_char, c_int, c_void};

/// Make a terminated copy without allowing a hidden suffix or an
/// infallible allocation. Match the caller's invalid-input status.
pub(super) fn c_string(
    value: &str,
    operation: &'static str,
    invalid: i32,
) -> Result<Vec<c_char>, OracleError> {
    if value.as_bytes().contains(&0) {
        return Err(OracleError {
            operation,
            status: invalid,
        });
    }
    let mut bytes = Vec::new();
    bytes
        .try_reserve_exact(value.len() + 1)
        .map_err(|_| OracleError {
            operation,
            status: -5,
        })?;
    bytes.extend(value.bytes().map(|b| b as c_char));
    bytes.push(0);
    Ok(bytes)
}

/// C++ borrows this receiver for a single synchronous query. No text
/// pointers survive the callback and a pair arrives in one call.
#[repr(C)]
pub(super) struct TextReceiver {
    /// Exclusive pointer to the pending Rust result.
    context: *mut c_void,
    /// Copy the first decimal string and, when present, the second.
    /// Lengths exclude terminators. Only a zero status accepts the result.
    receive: Option<
        unsafe extern "C" fn(*mut c_void, *const c_char, usize, *const c_char, usize) -> c_int,
    >,
}

/// Copy an optional minus sign and ASCII digits, optionally followed by
/// a slash and a nonzero unsigned denominator. Preserve the spelling.
/// CORE owns reduction and sign normalization. Reject malformed text
/// with −2, a length beyond `isize::MAX` with −6 and a refused copy with −5.
///
/// # Safety
/// A non-null, representable range must be readable throughout the copy.
unsafe fn copy_decimal(data: *const c_char, len: usize) -> Result<String, c_int> {
    if data.is_null() || len == 0 {
        return Err(-2);
    }
    if len > isize::MAX as usize {
        return Err(-6);
    }
    // SAFETY: the native string covers this many bytes, excluding its NUL.
    let bytes = unsafe { std::slice::from_raw_parts(data.cast::<u8>(), len) };
    let text = std::str::from_utf8(bytes).map_err(|_| -2)?;
    let digits = text.strip_prefix('-').unwrap_or(text);
    let (num, den) = digits.split_once('/').unwrap_or((digits, "1"));
    if num.is_empty()
        || !num.bytes().all(|b| b.is_ascii_digit())
        || !den.bytes().all(|b| b.is_ascii_digit())
        || !den.bytes().any(|b| b != b'0')
    {
        return Err(-2);
    }
    let mut result = String::new();
    result.try_reserve_exact(len).map_err(|_| -5)?;
    result.push_str(text);
    Ok(result)
}

/// Accept one complete delivery. A missing second pointer with zero
/// length denotes a singleton. Failed copies leave the result untouched.
/// Catch unwinding panics before returning to C++.
///
/// # Safety
/// A non-null context must point to an exclusively borrowed pending
/// result. Non-null input ranges must satisfy [`copy_decimal`].
unsafe extern "C" fn receive_text(
    context: *mut c_void,
    first: *const c_char,
    first_len: usize,
    second: *const c_char,
    second_len: usize,
) -> c_int {
    if context.is_null() {
        return -1;
    }
    std::panic::catch_unwind(|| {
        // SAFETY: text_result lends its local slot for this call only.
        let slot = unsafe { &mut *context.cast::<Option<(String, Option<String>)>>() };
        if slot.is_some() {
            return Err(-2);
        }
        // SAFETY: both native strings stay live through this callback.
        let first = unsafe { copy_decimal(first, first_len) }?;
        let second = if second.is_null() && second_len == 0 {
            None
        } else {
            Some(unsafe { copy_decimal(second, second_len) }?)
        };
        *slot = Some((first, second));
        Ok(())
    })
    .unwrap_or(Err(255))
    .map_or_else(|status| status, |()| 0)
}

/// Commit only a successful synchronous native call that delivered text.
/// The native writer must return the callback status, including 255
/// for a caught panic. A later native error discards even a complete
/// delivery. Success without a delivery gives −2.
fn text_result(
    operation: &'static str,
    call: impl FnOnce(TextReceiver) -> c_int,
) -> Result<(String, Option<String>), OracleError> {
    let mut pending: Option<(String, Option<String>)> = None;
    let status = call(TextReceiver {
        context: std::ptr::from_mut(&mut pending).cast(),
        receive: Some(receive_text),
    });
    if status != 0 {
        return Err(OracleError { operation, status });
    }
    pending.ok_or(OracleError {
        operation,
        status: -2,
    })
}

/// Require exactly one numeric result from the native query.
pub(super) fn text_output(
    operation: &'static str,
    call: impl FnOnce(TextReceiver) -> c_int,
) -> Result<String, OracleError> {
    match text_result(operation, call)? {
        (value, None) => Ok(value),
        _ => Err(OracleError {
            operation,
            status: -2,
        }),
    }
}

/// Require both components before publishing a fraction or complex pair.
pub(super) fn text_pair(
    operation: &'static str,
    call: impl FnOnce(TextReceiver) -> c_int,
) -> Result<(String, String), OracleError> {
    match text_result(operation, call)? {
        (first, Some(second)) => Ok((first, second)),
        _ => Err(OracleError {
            operation,
            status: -2,
        }),
    }
}

#[cfg(test)]
mod tests {
    //! Exercise rejection paths unreachable with the well-formed native writer.
    use super::*;

    /// Provide exact byte ranges without any spare terminator storage.
    fn send(out: &TextReceiver, first: &[u8], second: Option<&[u8]>) -> c_int {
        let (ptr, len) = second.map_or((std::ptr::null(), 0), |s| (s.as_ptr().cast(), s.len()));
        // SAFETY: both live slices and the receiver's slot last through the call.
        unsafe { out.receive.unwrap()(out.context, first.as_ptr().cast(), first.len(), ptr, len) }
    }

    /// A successful commit needs the requested arity and a zero final
    /// status. Even a successful callback cannot override a later failure.
    #[test]
    fn commit_requires_one_delivery_and_correct_arity() {
        assert_eq!(
            text_output("test", |out| send(&out, b"-12/5", None)).unwrap(),
            "-12/5"
        );
        assert_eq!(text_output("test", |_| 0).unwrap_err().status, -2);
        assert_eq!(
            text_output("test", |out| send(&out, b"1", Some(b"2")))
                .unwrap_err()
                .status,
            -2
        );
        assert_eq!(
            text_pair("test", |out| send(&out, b"1", None))
                .unwrap_err()
                .status,
            -2
        );
        assert_eq!(
            text_output("test", |out| {
                assert_eq!(send(&out, b"1", None), 0);
                send(&out, b"2", None)
            })
            .unwrap_err()
            .status,
            -2
        );
        assert_eq!(
            text_pair("test", |out| {
                assert_eq!(send(&out, b"1", Some(b"2")), 0);
                255
            })
            .unwrap_err()
            .status,
            255
        );
    }

    /// Malformed second components cannot turn the first into a result.
    /// Invalid pointers and excessive byte counts fail before dereference.
    #[test]
    fn reject_invalid_decimal_ranges() {
        for bad in [
            b"".as_slice(),
            b"-",
            b"1\0",
            b"1/",
            b"/3",
            b"0/00",
            b"1/2/3",
            b"\xff",
        ] {
            assert_eq!(
                text_pair("test", |out| send(&out, b"1", Some(bad)))
                    .unwrap_err()
                    .status,
                -2
            );
        }
        // SAFETY: the receiver must reject each invalid range before access.
        unsafe {
            assert_eq!(copy_decimal(std::ptr::null(), 3), Err(-2));
            assert_eq!(copy_decimal(b"1".as_ptr().cast(), usize::MAX), Err(-6));
            assert_eq!(
                receive_text(
                    std::ptr::null_mut(),
                    std::ptr::null(),
                    0,
                    std::ptr::null(),
                    0
                ),
                -1
            );
        }
    }
}
