//! NUL-terminated diagnostics owned by the calling thread. Success and
//! the fallback for a refused message buffer require no heap allocation.

use std::{
    cell::RefCell,
    ffi::c_char,
    fmt::{self, Write},
};

/// Bytes under construction. Append a single terminating zero at publication.
#[derive(Default)]
struct Message(
    /// UTF-8 with embedded NULs rendered as the two printable bytes `\0`.
    Vec<u8>,
);

impl Write for Message {
    /// Reserve the complete escaped fragment plus its final terminator.
    /// A refused fragment invalidates the whole diagnostic.
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let extra = text.bytes().filter(|&b| b == 0).count();
        let size = text
            .len()
            .checked_add(extra)
            .and_then(|n| n.checked_add(1))
            .ok_or(fmt::Error)?;
        self.0.try_reserve(size).map_err(|_| fmt::Error)?;
        if extra == 0 {
            self.0.extend_from_slice(text.as_bytes());
        } else {
            for b in text.bytes() {
                if b == 0 {
                    self.0.extend_from_slice(b"\\0");
                } else {
                    self.0.push(b);
                }
            }
        }
        Ok(())
    }
}

thread_local! {
    /// None selects the static fallback. An empty vector denotes success.
    static LAST_ERROR: RefCell<Option<Message>> = const { RefCell::new(Some(Message(Vec::new()))) };
}

/// Clear the previous message on success, releasing its storage.
pub(super) fn clear() {
    LAST_ERROR.set(Some(Message::default()));
}

/// Replace this thread's message without exposing a partial fragment.
/// A nested formatter may still have its own allocation requirements.
pub(super) fn set_last_error(message: impl fmt::Display) {
    let mut bytes = Message::default();
    let result = write!(bytes, "{message}").ok().map(|()| {
        if !bytes.0.is_empty() {
            bytes.0.push(0);
        }
        bytes
    });
    LAST_ERROR.set(result);
}

/// Borrow until the next status call on this thread or thread exit.
pub(super) fn pointer() -> *const c_char {
    LAST_ERROR.with_borrow(|slot| match slot {
        None => c"diagnostic storage unavailable".as_ptr(),
        Some(bytes) if bytes.0.is_empty() => c"".as_ptr(),
        Some(bytes) => bytes.0.as_ptr().cast(),
    })
}
