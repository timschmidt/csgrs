//! Estimate private-stack usage from resident pages on native Linux x86_64 and aarch64.
//!
//! Each successful measurement resets a descending anonymous stack above a
//! guard page and runs the callback there. The deepest resident page after
//! the call supplies a page-rounded extent. The reported depth subtracts the
//! extent observed for an empty callback, saturating at zero. Small calls
//! can share the calibration page. Residency measures touched memory and
//! depends on the kernel keeping those pages resident until the query.
//!
//! If reservation or calibration fails, the atlas runs on the calling thread.
//! A failed reset or residency query yields an absent depth for that call.
//! Overflowing the private stack can terminate the process.
//! Miri disables stack switching. As on unsupported hosts, the callback
//! runs on its caller and there is no stack measurement.
#![allow(unsafe_code)]

/// Own the guarded mapping, calibration and reusable residency buffer for one atlas.
#[cfg(all(
    not(miri),
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "aarch64")
))]
pub(crate) struct Probe {
    /// Start address of the mapping, including the protected lowest page.
    base: *mut u8,
    /// Total mapped bytes including the guard page.
    size: usize,
    /// Host page size in bytes.
    page: usize,
    /// Page-rounded extent observed during the empty calibration call.
    baseline: usize,
    /// Scratch space for one mincore status byte per usable page.
    resident: Vec<u8>,
}

#[cfg(all(
    not(miri),
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "aarch64")
))]
/// Reserve, calibrate and reuse one descending stack for sequential callbacks.
impl Probe {
    /// Round the requested bytes up to at least four pages including one guard.
    /// Return None when sizing, mapping, page setup, scratch reservation or calibration fails.
    pub(crate) fn new(size: usize) -> Option<Self> {
        if psm::StackDirection::new() != psm::StackDirection::Descending {
            return None;
        }
        // SAFETY: plain libc calls on a fresh private anonymous mapping that
        // this probe owns until Drop unmaps it.
        unsafe {
            let page = usize::try_from(libc::sysconf(libc::_SC_PAGESIZE)).ok()?;
            if page == 0 {
                return None;
            }
            let pages = size.div_ceil(page).max(4);
            let size = pages.checked_mul(page)?;
            let base = libc::mmap(
                std::ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_PRIVATE | libc::MAP_ANONYMOUS | libc::MAP_NORESERVE,
                -1,
                0,
            );
            if base == libc::MAP_FAILED {
                return None;
            }
            // Transparent huge pages would make residency 2 MiB granular.
            if libc::madvise(base, size, libc::MADV_NOHUGEPAGE) != 0
                || libc::mprotect(base, page, libc::PROT_NONE) != 0
            {
                libc::munmap(base, size);
                return None;
            }
            let mut probe = Self {
                base: base.cast(),
                size,
                page,
                baseline: 0,
                resident: Vec::new(),
            };
            probe.resident.try_reserve_exact(pages - 1).ok()?;
            probe.resident.resize(pages - 1, 0);
            let ((), depth) = probe.run(|| ());
            probe.baseline = depth?;
            Some(probe)
        }
    }

    /// Return the writable start and byte length immediately above the guard.
    fn usable(&self) -> (*mut u8, usize) {
        // SAFETY: the guard page lies inside the mapping.
        (unsafe { self.base.add(self.page) }, self.size - self.page)
    }

    /// Run `f` on the private stack. Return its calibrated page extent
    /// in bytes, or no depth if reset or residency measurement failed.
    ///
    /// Catch unwinding panics on the private stack and resume them after
    /// switching back. An aborting panic terminates the process.
    pub(crate) fn run<R>(&mut self, f: impl FnOnce() -> R) -> (R, Option<usize>) {
        let (low, len) = self.usable();
        // SAFETY: `low..low+len` is our own writable private mapping; after
        // DONTNEED its pages read as zero and are not resident.
        let reset = unsafe { libc::madvise(low.cast(), len, libc::MADV_DONTNEED) } == 0;
        // SAFETY: page-aligned base and size within the mapping; the callback
        // cannot unwind because every panic is caught inside it.
        let outcome = unsafe {
            psm::on_stack(low, len, || {
                std::panic::catch_unwind(std::panic::AssertUnwindSafe(f))
            })
        };
        let depth = if reset {
            self.high_water(low, len)
        } else {
            None
        };
        match outcome {
            Ok(value) => (value, depth.map(|d| d.saturating_sub(self.baseline))),
            Err(payload) => std::panic::resume_unwind(payload),
        }
    }

    /// Report bytes from the top to the start of the lowest resident page.
    /// A failed query or entirely nonresident interval has no usable reading.
    fn high_water(&mut self, low: *mut u8, len: usize) -> Option<usize> {
        let pages = len / self.page;
        let resident = &mut self.resident[..pages];
        // SAFETY: `low..low+len` is mapped; the slice has one byte per page.
        if unsafe { libc::mincore(low.cast(), len, resident.as_mut_ptr()) } != 0 {
            return None;
        }
        let lowest = resident.iter().position(|r| r & 1 == 1)?;
        Some(len - lowest * self.page)
    }
}

#[cfg(all(
    not(miri),
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "aarch64")
))]
/// Release the entire mapping, including its guard and any locked pages.
impl Drop for Probe {
    /// Return the owned address range to the operating system.
    fn drop(&mut self) {
        // SAFETY: unmaps exactly the mapping created in `new`.
        unsafe { libc::munmap(self.base.cast(), self.size) };
    }
}

/// Unsupported hosts report no stack depth.
#[cfg(not(all(
    not(miri),
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "aarch64")
)))]
pub(crate) struct Probe;

#[cfg(not(all(
    not(miri),
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "aarch64")
)))]
/// Provide the same call interface on platforms without the native probe.
impl Probe {
    /// Decline private-stack reservation on this host.
    pub(crate) fn new(_size: usize) -> Option<Self> {
        None
    }
    /// Execute on the calling thread and leave depth unavailable.
    pub(crate) fn run<R>(&mut self, f: impl FnOnce() -> R) -> (R, Option<usize>) {
        (f(), None)
    }
}

/// Exercise native stack reservation and residency at the operating-system boundary.
#[cfg(all(
    test,
    not(miri),
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "aarch64")
))]
mod tests {
    use super::Probe;

    /// Every byte count whose page rounding exceeds usize has no mapping.
    #[test]
    fn unrepresentable_reservation_is_unavailable() {
        assert!(Probe::new(usize::MAX).is_none());
    }

    /// A write that leaves zero bytes still touches the deepest usable page.
    #[test]
    fn zero_filled_resident_page_contributes_its_full_extent() {
        let mut probe = Probe::new(1 << 20).unwrap();
        let (low, len) = probe.usable();
        // SAFETY: the lowest usable byte belongs to the inactive writable stack.
        unsafe { low.write_volatile(0) };
        assert_eq!(probe.high_water(low, len), Some(len));
    }

    /// Linux rejects DONTNEED on locked pages. Preserve the callback and suppress
    /// the contaminated depth on hosts that permit locking one private page.
    #[test]
    fn failed_reset_preserves_result_and_next_clean_measurement() {
        let mut probe = Probe::new(1 << 20).unwrap();
        let (low, _) = probe.usable();
        // SAFETY: the lowest usable page lies wholly within the owned mapping.
        if unsafe { libc::mlock(low.cast(), probe.page) } != 0 {
            eprintln!("one-page mlock unavailable on this host");
            return;
        }
        assert_eq!(probe.run(|| 17), (17, None));
        // SAFETY: this is the page locked above. Drop also releases the mapping.
        assert_eq!(unsafe { libc::munlock(low.cast(), probe.page) }, 0);
        let (value, depth) = probe.run(|| 23);
        assert_eq!(value, 23);
        assert!(depth.is_some());
    }
}

/// Without a native stack switch, preserve the callback result and
/// distinguish an unavailable measurement from a measured zero.
#[cfg(not(all(
    not(miri),
    target_os = "linux",
    any(target_arch = "x86_64", target_arch = "aarch64")
)))]
#[test]
fn unsupported_probe_reports_no_depth() {
    assert!(Probe::new(1 << 20).is_none());
    let mut calls = 0;
    let measured = Probe.run(|| {
        calls += 1;
        23
    });
    assert_eq!(calls, 1);
    assert_eq!(measured, (23, None));
}
