/// Run work with the selected x86 rounding, flush-to-zero and denormals-are-zero bits.
/// Check hardware support before loading the register and restore thread state on unwind.
fn in_mxcsr_mode<T>(mode: u32, work: impl FnOnce() -> T) -> T {
    /// Restore the calling thread’s original control and status bits on scope exit.
    struct Restore(
        /// Complete register value saved before installing the test mode.
        u32,
    );
    impl Drop for Restore {
        /// Load the saved register even if a mode assertion unwinds.
        fn drop(&mut self) {
            // SAFETY: restore a value read from this thread's MXCSR register.
            unsafe {
                core::arch::asm!("ldmxcsr [{}]", in(reg) &self.0, options(nostack, preserves_flags));
            }
        }
    }
    let mut original = 0u32;
    // SAFETY: valid writable four-byte storage; MXCSR belongs to the calling thread.
    unsafe {
        core::arch::asm!("stmxcsr [{}]", in(reg) &mut original, options(nostack, preserves_flags));
    }
    let _restore = Restore(original);
    /// Aligned FXSAVE storage used to read the processor’s writable MXCSR mask.
    #[repr(align(16))]
    struct FxSave(
        /// Hardware-defined 512-byte save area containing MXCSR_MASK at byte 28.
        [u8; 512],
    );
    let mut saved = FxSave([0; 512]);
    // SAFETY: FXSAVE writes exactly 512 bytes to aligned writable storage.
    // It observes processor state without changing the active control modes.
    unsafe {
        core::arch::asm!("fxsave [{}]", in(reg) saved.0.as_mut_ptr(), options(nostack, preserves_flags));
    }
    let reported = u32::from_le_bytes(saved.0[28..32].try_into().unwrap());
    let supported = if reported == 0 { 0xffbf } else { reported };
    let flags =
        (original & !0xe040) | 0x1f80 | ((mode & 3) << 13) | ((mode & 4) << 13) | ((mode & 8) << 3);
    assert_eq!(
        flags & !supported,
        0,
        "requested MXCSR mode is unavailable on this CPU"
    );
    // SAFETY: reserved bits were checked against the processor's reported mask.
    // The original value is restored on unwind/return.
    unsafe {
        core::arch::asm!("ldmxcsr [{}]", in(reg) &flags, options(nostack, preserves_flags));
    }
    let mut active = 0u32;
    // SAFETY: writable four-byte storage, as for the original read above.
    unsafe {
        core::arch::asm!("stmxcsr [{}]", in(reg) &mut active, options(nostack, preserves_flags));
    }
    assert_eq!(active & 0xe040, flags & 0xe040);
    eprintln!("MXCSR mode={mode} supported={supported:08x} active={active:08x}");
    std::hint::black_box(work)()
}
