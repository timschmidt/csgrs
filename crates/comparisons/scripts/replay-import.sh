#!/usr/bin/env bash
# Reassemble the original comparison import in a disposable SHA-1 index.
# No archived code runs. Only the current verifier reads the reconstructed files.
set -euo pipefail

if (( $# < 1 || $# > 2 )); then
    echo "Usage: bash scripts/replay-import.sh EVIDENCE_REPOSITORY [PAYLOAD_DIRECTORY]" >&2
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
source_revision=dcaad2168134fdb25dba2ec6c5418dabd30812a4
evidence_revision=b20000e377626a41b6ff8e6f87aee2b20ebd7865
unset GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE GIT_COMMON_DIR GIT_OBJECT_DIRECTORY
export GIT_NO_REPLACE_OBJECTS=1 GIT_LFS_SKIP_SMUDGE=1
temp=$(mktemp -d)
trap 'rm -rf -- "$temp"' EXIT
git init -q --object-format=sha1 "$temp"
for repo in "$here" "$1"; do
    git -C "$repo" rev-parse --path-format=absolute --git-path objects
done > "$temp/.git/objects/info/alternates"

git -C "$temp" read-tree "$source_revision:crates/comparisons"
for tree in audits integration; do
    git -C "$temp" read-tree --prefix="$tree/" "$evidence_revision:crates/comparisons/$tree"
done
git -C "$temp" -c checkout.workers=4 checkout-index -a

# The three excluded packages need real index blobs. For LFS the index must
# retain each pointer while the working file holds the corresponding payload.
payloads=${2-}
materialize() {
    local name=${1##*/}
    if [[ -n $payloads ]]; then
        cp -- "$payloads/$name" "$temp/$1"
    else
        curl --fail --silent --show-error --location --retry 2 --output "$temp/$1" "$2"
    fi
}
for package in computable-0.1.0 computable-real-0.3.0 reals-0.4.0; do
    path="audits/tmp/$package.crate"
    materialize "$path" "https://static.crates.io/crates/${package%-*}/$package.crate"
    git -C "$temp" add -f -- "$path"
done
for name in matrix-function-memcheck.vgcore point-demand-cost-cpu.jsonl point-history-cost-cpu.jsonl \
            point-wasm-cost.jsonl zero-factor-wasm-qualification-v72.stdout; do
    path="audits/continuation/calcium/results/$name"
    materialize "$path" "https://media.githubusercontent.com/media/timschmidt/csgrs-evidence/$evidence_revision/crates/comparisons/$path"
done

python3 -B "$here/verify-import.py" --root "$temp" --staged --output "$temp/report.json"
cmp "$temp/report.json" "$temp/integration/validation/staged-integrity.json"
