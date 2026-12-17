# Shared by the crate-local native LLVM coverage commands. Each caller sets
# crate_dir and then selects the Cargo configurations and optional line threshold.
: "${crate_dir:?expected the crate directory from the coverage wrapper}"
crate_dir=$(cd -P -- "$crate_dir" && pwd -P)
package=${crate_dir##*/}
if [[ -n ${CARGO_TARGET_DIR:-} ]]; then
    target_dir=$CARGO_TARGET_DIR
    [[ $target_dir = /* ]] || target_dir=$crate_dir/$target_dir
    # Several crates can use one Cargo cache. Keep their reports separate.
    report_root=$target_dir/coverage-reports/$package
else
    target_dir=$crate_dir/target/coverage
    report_root=$target_dir
fi
export CARGO_TARGET_DIR=$target_dir
coverage_tool=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$crate_dir" || exit 1
workspace_manifest=$(cargo locate-project --workspace --message-format plain)
workspace_dir=${workspace_manifest%/*}
host=$(rustc -vV | sed -n 's/^host: //p')
llvm="$(rustc --print sysroot)/lib/rustlib/$host/bin"
if [[ ! -x $llvm/llvm-cov || ! -x $llvm/llvm-profdata ]]; then
    echo "coverage requires rustup component add llvm-tools-preview" >&2
    exit 1
fi
command -v jq >/dev/null || { echo "coverage requires jq" >&2; exit 1; }

mkdir -p "$report_root"
run_dir=$(mktemp -d "$report_root/.profiles.XXXXXXXX")
trap 'rm -rf -- "$run_dir"' EXIT
export LLVM_PROFILE_FILE="$run_dir/$package-%p-%m.profraw"
base_flags=${RUSTFLAGS:-}
base_encoded_flags=${CARGO_ENCODED_RUSTFLAGS:-}

# Record objects from exactly the Cargo configuration that will execute. A
# failed build or malformed manifest must propagate even after emitting rows.
run_configuration() {
    local label=$1 metadata=$2
    shift 2
    echo "Coverage configuration: $label"
    local salt="metadata=${package}_coverage_$metadata"
    if [[ -v CARGO_ENCODED_RUSTFLAGS ]]; then
        local sep=$'\x1f'
        export CARGO_ENCODED_RUSTFLAGS="${base_encoded_flags:+$base_encoded_flags$sep}-C${sep}instrument-coverage${sep}-C${sep}$salt"
    else
        export RUSTFLAGS="${base_flags:+$base_flags }-C instrument-coverage -C $salt"
    fi
    local command=(cargo test --locked --target "$host" "$@")
    # Keep compiler diagnostics on stderr when the temporary artifact
    # stream is removed after a build failure.
    "${command[@]}" --no-run --message-format=json-render-diagnostics > "$run_dir/build.jsonl"
    jq -r '
        select(.reason == "compiler-artifact" and .executable != null)
        | select(.profile.test or (.target.kind | index("bin") != null))
        | .executable
    ' "$run_dir/build.jsonl" >> "$run_dir/objects"
    # rustc writes a make depfile beside each Cargo rlib. Use its source
    # prerequisites to distinguish test-only files from library sources, even
    # when modules use #[path], include!, or feature-dependent declarations.
    local artifact stem depfile
    jq -r --arg source "$crate_dir/src/lib.rs" '
        select(.reason == "compiler-artifact" and .target.src_path == $source and (.profile.test | not))
        | .filenames[] | select(endswith(".rlib"))
    ' "$run_dir/build.jsonl" > "$run_dir/libraries"
    if [[ ! -s $run_dir/libraries ]]; then echo "missing ordinary library artifact" >&2; return 1; fi
    while IFS= read -r artifact; do
        stem=${artifact##*/lib}
        depfile=${artifact%/*}/${stem%.rlib}.d
        cat "$depfile" >> "$run_dir/library-deps"
    done < "$run_dir/libraries"
    "${command[@]}" --quiet
}

# Retain annotated HTML, text, merged profile and object inventory for inspection.
# The helper's own host build uses ordinary flags and cannot add test profiles.
finish_coverage() {
    local profile=$report_root/$package.profdata
    local text=$report_root/coverage.txt
    local manifest=$report_root/test-objects.txt
    local html=$report_root/html
    local -a objects profiles filters args
    sort -u "$run_dir/objects" > "$manifest"
    mapfile -t objects < "$manifest"
    shopt -s nullglob
    profiles=("$run_dir"/*.profraw)
    if (( ! ${#objects[@]} || ! ${#profiles[@]} )); then
        echo "coverage requires both test executables and raw profiles" >&2
        return 1
    fi
    "$llvm/llvm-profdata" merge --failure-mode=any -sparse "${profiles[@]}" -o "$profile"
    args=("${objects[0]}" "--instr-profile=$profile")
    local object
    for object in "${objects[@]:1}"; do args+=(--object "$object"); done
    # LLVM normalizes --sources arguments but can store an unnormalized
    # #[path] spelling in the mapping. Select by physical location, excluding
    # the other mapped names verbatim when rendering the raw reports.
    "$llvm/llvm-cov" export "${args[@]}" --summary-only |
        jq -j '.data[].files[].filename | ., "\u0000"' > "$run_dir/sources"
    local source physical pattern has_source=false
    filters=()
    while IFS= read -r -d '' source; do
        if [[ $source = "$crate_dir/"* && $source = *.rs ]]; then
            physical=$(realpath "$source")
            if [[ $physical = "$crate_dir/src/"* ]]; then
                has_source=true
                continue
            fi
        fi
        pattern=$(printf '%s' "$source" | sed 's/[][\\.^$*+?(){}|]/\\&/g')
        filters+=("--ignore-filename-regex=^$pattern$")
    done < "$run_dir/sources"
    if [[ $has_source = false ]]; then echo "no crate sources to measure" >&2; return 1; fi

    echo "Instrumented crate source (including mapped tests):"
    "$llvm/llvm-cov" report "${args[@]}" "${filters[@]}"
    mkdir -p "$html"
    find "$html" -mindepth 1 -delete
    "$llvm/llvm-cov" show "${args[@]}" --format=html "--output-dir=$html" \
        --show-instantiations=false --show-line-counts-or-regions "${filters[@]}"
    "$llvm/llvm-cov" show "${args[@]}" --format=text --use-color=false \
        --show-instantiations=false --show-line-counts-or-regions "${filters[@]}" > "$text"

    echo "HTML report: $html/index.html"
    echo "Annotated text report: $text"
    echo "Mapped crate lines after test-source exclusions:"
    # LLVM can select just one of several object-local mappings of the same
    # function in a combined view. Union separate listings in the gate so
    # object order cannot hide a hit. Stream them to bound temporary storage.
    local diagnostic empty_object
    for object in "${objects[@]}"; do
        if ! "$llvm/llvm-cov" export "$object" "--instr-profile=$profile" --format=lcov \
            --skip-functions --skip-expansions 2> "$run_dir/llvm.err"; then
            # A cfg-disabled test harness can link zero instrumented functions.
            # It contributes no mappings. Preserve every other LLVM error.
            diagnostic=$(< "$run_dir/llvm.err")
            empty_object="error: failed to load coverage: '$object': no coverage data found"
            if [[ $diagnostic == "$empty_object" || $diagnostic == "$empty_object"$'\nerror: could not load coverage information' ]]; then
                continue
            fi
            cat "$run_dir/llvm.err" >&2
            exit 1
        fi
        cat "$run_dir/llvm.err" >&2
    done | env -u RUSTFLAGS -u CARGO_ENCODED_RUSTFLAGS -u LLVM_PROFILE_FILE \
        cargo run --quiet --locked --manifest-path "$coverage_tool/Cargo.toml" --target "$host" -- \
        --lcov "$crate_dir" "$workspace_dir" "$run_dir/library-deps" "$@"
}
