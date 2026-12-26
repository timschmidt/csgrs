
## `LLVMFuzzerInitialize`

Before the first input, libFuzzer calls this hook once with its argument
pointers. The binding ignores the arguments and installs a panic hook that
calls the previous hook and then aborts so the crash stack is available.
This target supplies no further initialization. The hook returns zero.

## `rust_fuzzer_test_input`

The binding passes a borrowed byte slice from `LLVMFuzzerTestOneInput`.
The runner signature below determines how the adapter handles that slice.

- For `&[u8]`, the adapter forwards the original bytes, including empty inputs.
- For other types, the adapter rejects lengths below the lower bound from
  `Arbitrary::size_hint(0)` before decoding or debug output. It then calls
  `arbitrary_take_rest` on the whole slice. A decoding error returns `-1`
  without running the target.

The binding caches `RUST_LIBFUZZER_DEBUG_PATH` on first lookup. With a valid
Unicode setting, the adapter skips the runner and creates or truncates that
file. It writes the byte slice in debug format and returns `0` for a byte
runner. For a typed runner it writes the pretty-printed value or decoding
error and returns `-1`. File creation or write failure panics.

## `__libfuzzer_sys_run`

This separate, non-inlined frame runs the checks described above and helps
distinguish crashes in different targets. A normal `()` return, including
an early return, maps to `Corpus::Keep`. The adapter returns `0` for
`Corpus::Keep` and `-1` for `Corpus::Reject`. Eligibility for the corpus
does not guarantee retention or certify that a geometric operation completed.
