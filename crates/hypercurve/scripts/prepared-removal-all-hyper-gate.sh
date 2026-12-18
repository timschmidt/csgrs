#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: scripts/prepared-removal-all-hyper-gate.sh \
    --immediate-evidence PATH --artifacts DIR [--correctness-only|--performance-only]

Run the second-tier cross-stack gate for removing prepared machinery below
Hypercurve. PATH must be a nonempty report from the already-passed immediate
API gate, including its correctness, executed timing, Callgrind, Heaptrack,
binary-size, and static-callgraph results.

Run the requested phases once in the root Cargo workspace and once in
crates/hypervoxel, with locked dependencies and all features. By default,
both correctness commands precede both benchmark commands. A phase-only
run is partial. Use a separate artifact directory for each run to retain
logs and Git snapshots. The report contents and benchmark results need
human review. This script checks report presence and records its digest.
EOF
}

immediate_evidence=
artifact_dir=
run_correctness=true
run_performance=true

while (($# > 0)); do
    case "$1" in
        --immediate-evidence)
            if (( $# < 2 )); then usage >&2; exit 2; fi
            immediate_evidence=$2
            shift 2
            ;;
        --artifacts)
            if (( $# < 2 )); then usage >&2; exit 2; fi
            artifact_dir=$2
            shift 2
            ;;
        --correctness-only)
            run_performance=false
            shift
            ;;
        --performance-only)
            run_correctness=false
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            usage >&2
            exit 2
            ;;
    esac
done

if [[ "$run_correctness" == false && "$run_performance" == false ]]; then
    echo "error: select at most one phase-only option" >&2
    exit 2
fi
if [[ ! -f "$immediate_evidence" || ! -s "$immediate_evidence" ]]; then
    echo "error: --immediate-evidence must name a nonempty first-tier gate report" >&2
    exit 2
fi
if [[ -z "$artifact_dir" ]]; then
    echo "error: --artifacts is required" >&2
    exit 2
fi

immediate_evidence=$(realpath -- "$immediate_evidence")
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$script_dir/../../.." && pwd)
mkdir -p -- "$artifact_dir"
artifact_dir=$(cd -- "$artifact_dir" && pwd)

# Cargo expands --workspace from any member. Hypervoxel has a separate
# workspace, including the voxelis and VTM packages.
workspaces=(root hypervoxel)
declare -A roots=([root]="$repo" [hypervoxel]="$repo/crates/hypervoxel")
for name in "${workspaces[@]}"; do
    if [[ ! -f "${roots[$name]}/Cargo.toml" ]]; then
        echo "error: missing ${roots[$name]}/Cargo.toml" >&2
        exit 2
    fi
done

# Test file identity before any truncating redirection, including tee.
for output in "$artifact_dir"/source-state{,-after}.txt "$artifact_dir"/{root,hypervoxel}-{correctness,all-benchmarks}.log; do
    if [[ "$immediate_evidence" -ef "$output" ]]; then
        echo "error: output would overwrite first-tier evidence: $output" >&2
        exit 2
    fi
done

# Both Cargo workspaces share one Git checkout. A short status records
# changed paths but cannot reconstruct uncommitted edits.
source_state() {
    git -C "$repo" rev-parse HEAD
    git -C "$repo" status --short
}

{
    echo "immediate_evidence=$immediate_evidence"
    sha256sum -- "$immediate_evidence"
    echo "correctness=$run_correctness performance=$run_performance"
    source_state
} >"$artifact_dir/source-state.txt"

# Retain combined output and propagate a failed command or a failed log write.
run_phase() {
    local phase=$1 name
    shift
    for name in "${workspaces[@]}"; do
        echo "== $phase: $name =="
        (
            cd -- "${roots[$name]}"
            cargo "$@"
        ) 2>&1 | tee "$artifact_dir/$name-$phase.log"
    done
}

if [[ "$run_correctness" == true ]]; then
    run_phase correctness test --locked --workspace --all-features --all-targets
fi
if [[ "$run_performance" == true ]]; then
    run_phase all-benchmarks bench --locked --workspace --all-features
fi

source_state >"$artifact_dir/source-state-after.txt"
echo "Requested commands completed. Review the selected phase logs before accepting removal."
