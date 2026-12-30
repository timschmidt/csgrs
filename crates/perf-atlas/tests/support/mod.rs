//! Temporary files for exercising the atlas writer and reading its JSON output.

/// Reserve a unique path before measuring. Close the file handle so the
/// writer can reopen it. Callers check removal explicitly after reading.
/// On WASI the host must preopen a writable TMPDIR or working directory.
pub fn report_path() -> tempfile::TempPath {
    #[cfg(target_os = "wasi")]
    let file =
        tempfile::NamedTempFile::new_in(std::env::var_os("TMPDIR").unwrap_or_else(|| ".".into()));
    #[cfg(not(target_os = "wasi"))]
    let file = tempfile::NamedTempFile::new();
    file.unwrap().into_temp_path()
}
