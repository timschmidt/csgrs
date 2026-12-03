//! Evidence lines from one child libtest, including single-threaded harness output.

/// Return the only line with the requested marker, after removing the named
/// test's optional libtest prefix. Missing and duplicate records give `None`.
pub fn unique<'a>(stdout: &'a str, case: &str, marker: &str) -> Option<&'a str> {
    let label = format!("test {case} ... ");
    let mut records = stdout
        .lines()
        .map(|line| line.strip_prefix(&label).unwrap_or(line))
        .filter(|line| line.starts_with(marker));
    let record = records.next()?;
    records.next().is_none().then_some(record)
}
