# Native library line coverage

Run `scripts/coverage.sh` from the Hyperlattice, Hyperlimit, Hyperreal,
Hypersolve or Hypertri crate. Each command selects that crate's features and
test targets. The shared reporter requires Bash with `mapfile -d`, jq, realpath, Cargo
and the host toolchain's `llvm-tools-preview` component.

The raw LLVM table, HTML and annotated text include mapped Rust files under
the crate's `src` directory. The final table restricts that view to sources
listed by rustc in at least one ordinary library build for the selected
configurations. For example, a file loaded exclusively by a unit test is
absent from the library dependency list. A binary-only file can appear in
the raw view. Files without instrumented executable lines have no row count.

For each eligible source, the reporter parses Rust modules and free
functions and excludes lines wholly inside a test definition. It recognizes
`#[test]` and cfg conditions proved false when `test` is false. It keeps
mixed production/test lines and treats other feature and target predicates
as unknown. Macro-generated code, associated items with separate cfg guards
and expression-level cfg can contribute counts when LLVM maps them to a
retained source line. The gate streams LLVM's LCOV export for each executable.
Each record names its source even when the executable maps just one file.
Absolute LLVM paths are resolved before checking whether they belong to the
crate. LLVM paths and ordinary library depfiles identify the same physical
source, including modules loaded through a relative `#[path]` attribute.
The gate counts each mapped physical line once across configurations and
credits a hit if any mapping executed it. Only absolute source headings
can enter the report. Use the source revision that produced the listing.
Out-of-range lines fail, but edits can leave stale numbers in range.
Rustdoc item coverage, branches and correctness need separate checks.

In eligible files, LCOV counts must be unsigned decimal integers that fit
in `u64`. Annotated listings also accept positive abbreviations such as
`1.02k` and `1.58M`. A decimal point needs digits on both sides. A sign
or exponent invalidates the count. The reporter uses the abbreviation
only to establish a hit.

Empty reports fail. Hypersolve defaults to an 85% minimum and Hypertri to
95%. The corresponding overrides are `HYPERSOLVE_MIN_PRODUCTION_LINE_COVERAGE`
and `HYPERTRI_MIN_PRODUCTION_LINE_COVERAGE`. Each gate compares the unrounded fraction before displaying two decimal
places. The other crates require a nonempty report and set no percentage floor.

Output defaults to the crate's `target/coverage`. An explicit
`CARGO_TARGET_DIR` selects the Cargo cache and places reports in
`coverage-reports/<crate>` inside it. Relative paths resolve from the crate
directory. Each run replaces the crate's annotated `html/`, `coverage.txt`,
merged profile and `test-objects.txt`. Use distinct target directories for
concurrent runs of the same crate. Raw profiles use a temporary directory
removed on normal exit or failure. The Cargo cache remains available for reuse.

Run the reporter fixtures from the repository root with
`cargo test --locked --manifest-path scripts/coverage-lines/Cargo.toml`. Run
`scripts/coverage-lines/tests/runner.sh` for the native end-to-end fixture.
It checks a crate and cache with spaces in their paths, a test harness with
no mappings, an exact-threshold pass, build and gate failures, compiler
diagnostics and raw-profile cleanup. Compiler diagnostics go to standard
error so they survive deletion of the temporary Cargo artifact stream.
The fixture removes its temporary crate and build products on exit.

## Documentation inside Rust blocks

Private Rustdoc skips declarations inside function bodies and other blocks.
The separate `rustdoc-locals` binary uses the same Rust parser as the LLVM
reporter. From the repository root, check tracked working tree sources with

```sh
git ls-files -z -- '*.rs' | cargo run --quiet --locked --release \
    --manifest-path scripts/coverage-lines/Cargo.toml --bin rustdoc-locals
```

Supply a nonempty list of NUL-terminated UTF-8 paths on standard input.
Each occurrence contributes to the count. A gap prints the path, one-based
line and column, and identifier or tuple field. Exit 0 means every visited
declaration has nonblank literal documentation, 1 reports gaps, and 2
indicates an input or parse error.

The scan includes disabled branches, local functions, constants, statics,
types, fields, variants, modules, associated items, foreign declarations
and macro definitions. It reads each static inside `thread_local!`,
`std::thread_local!` and `::std::thread_local!` as a separate declaration.
Place the key's documentation inside the invocation, directly above the
static. The scan also visits blocks inside module-level key initializers.

For `fuzz_target!` and `libfuzzer_sys::fuzz_target!`, the scan visits
blocks in the optional `init:` expression, the closure signature and its
body. For the repository's `counted_bindings!` macro it visits each Rust
method body. Use `--all-items` to check the method declarations themselves
at file scope. Each written method counts once. Check libFuzzer entry
points and generated wasm32 adapters separately in compiler output.

For `proptest!` and `proptest::proptest!`, including absolute paths, the
checker visits blocks in configurations, strategies, input types and case
bodies. It understands both named cases and anonymous closures. A shared
configuration counts once at its source location. Document each named case
above its function inside the invocation. Check helpers in the body separately.
An unreadable invocation of any recognized form invalidates the scan.
Parsing these forms checks source coverage. Only expansion and compilation
can establish that the macro accepts the input.

## Checking declarations throughout a file

Use `--all-items` to include declarations outside blocks. For example, to
check the property tests and helper in Hypersolve's residual suite, run

```sh
printf '%s\0' crates/hypersolve/tests/residual_props.rs |
    cargo run --quiet --locked --release \
        --manifest-path scripts/coverage-lines/Cargo.toml --bin rustdoc-locals -- --all-items
```

This counts nonblank literal prose at the declaration site. For example,
an inline module can carry its own inner comment. A bare `mod other;`
reports a gap even if `other.rs` has introductory prose. Check the actual
module path and the compiler's rendered documentation in that case.
Similarly, `#[doc = include_str!(...)]` needs a separate expansion check.
The file introduction itself does not count as a named declaration.

Both scopes match macro paths by spelling. They cannot resolve aliases or
shadowing. They skip local variable bindings, imports and other macro token
bodies, and cannot evaluate conditional or computed documentation. Check
generated items in compiler expansions, test listings and private Rustdoc
builds. A literal comment still needs semantic review. The default package
executable remains the LLVM line reporter.
