# Hyper stack scientific manuscript

[LaTeX source](hyper-stack.tex) and [generated tables](results.tex) for
*Exact Geometry as a Compositional Contract: Design and Admission in the Hyper
Stack*. This is a working scientific and educational draft, not a submitted or
publication-ready paper. Authorship, venue, independent technical review,
a distributable reproducibility bundle and broader replication remain open.

The nine-page draft distinguishes desired contracts, inspected implementation,
elementary proofs and historical experimental observations. Its tables were
recomputed from 476 retained process observations. Unfavorable measurements,
interrupted runs, missing historical artifacts, rejected native changes and
open downstream/release work remain explicit.

## Verify the table data

From this directory, point the [checker](check_tables.py) at a local Git
checkout of [csgrs-evidence](https://github.com/timschmidt/csgrs-evidence).
It needs Python 3, Git and access to the blobs at
`b20000e377626a41b6ff8e6f87aee2b20ebd7865`. A partial clone may fetch
missing objects. The working branch can stay as it is.

```sh
python3 check_tables.py /path/to/csgrs-evidence
```

The checker reads the E46 and E51 archives without extracting files to
disk. It checks the selected member digests, successful process outcomes
and recorded certainty. It recomputes the ten small-batch rows and three
grouped rows from decimal timings and checks the two library summaries
separately. It exits unsuccessfully on a mismatch. This checks the
published data rows. The original binaries are not run.

## Build the PDF

From this directory, run three passes in the same fresh directory to
resolve references.

```sh
(
set -e
output=$(mktemp -d)
for pass in 1 2 3; do
  pdflatex -no-shell-escape -halt-on-error -interaction=nonstopmode \
    -output-directory="$output" hyper-stack.tex
done
printf 'Build directory %s\n' "$output"
)
```

Inspect `hyper-stack.log` in that directory for missing characters, unresolved
references and layout warnings before accepting the render. PDF metadata
may vary across builds.

The rendered PDF and previews remain in the physical locations pinned by the
[document evidence](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/docs/evidence/2026-10-17-scientific-manuscript/README.md).
They are not duplicated in Git. Rendering this paper does not validate geometry,
admit the cache candidate or complete the plan.
