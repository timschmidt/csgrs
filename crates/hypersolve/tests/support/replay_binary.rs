//! Select the child that replays the source supplied by a native test parent.
/// Expose the standard library's current executable lookup on wasm32. A native
/// parent supplies the selected replay case to the guest.
#[cfg(target_arch = "wasm32")]
pub use std::env::current_exe as path;

#[cfg(not(target_arch = "wasm32"))]
use std::{io, path::PathBuf};

/// Use the driver path configured at compile time, or locate the running
/// test executable. Propagate lookup errors when using the latter path.
#[cfg(not(target_arch = "wasm32"))]
#[inline]
pub fn path() -> io::Result<PathBuf> {
    match option_env!("HYPERSOLVE_REPLAY_DRIVER") {
        Some(driver) => Ok(PathBuf::from(driver)),
        None => std::env::current_exe(),
    }
}
