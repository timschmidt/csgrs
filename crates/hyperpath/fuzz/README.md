# Hyperpath fuzzing

The suite covers line, arc, conic, and Bezier arrangements; PCB geometry and
fabrication rules; Specctra import/export; CAM; routing; keepouts; and feed
schedules. `hyperreal_representations` crosses all eight public Hyperreal
structural kinds against each other through translated exact path topology.

```sh
cargo check --manifest-path fuzz/Cargo.toml --bins
cargo +nightly fuzz run hyperreal_representations --fuzz-dir fuzz -- -max_total_time=30
```

Replay the following targets’ boundary cases without a fuzzing runtime.
Each target and its regression tests call the same checker in `tests/support`.

```sh
cargo test --locked -p hyperpath --test routing_replay --test pcb_replay --test representation_replay
```

| Target | Minimum input | Independent check |
| --- | --- | --- |
| `routing_feed` | 8 bytes | Peak acceleration and speed for jerk `j` and quarter time `q` are `j q` and `j q²`. Unit values meet both unit caps. |
| `routing_keepout` | 5 bytes | Compare each bump window against the closed disc's horizontal diameter and check the emitted length. A tangent disc also blocks zero extension. |
| `pcb_orthogonal_pad` | 16 bytes | Compare both rectangular pad representations to the integer gap from the trace. Odd spans require half-grid centers. |
| `pcb_convex_pad` | 18 bytes | Check the diamond’s board margin and the vertical gap between a rectangle and a horizontal sweep. |
| `pcb_obround_pad` | 18 bytes | Use the extreme spine coordinate plus the radius for board clearance. A point spine gives a disk. |
| `pcb_oriented_rect_pad` | 18 bytes | Bound rotated corners by the half-diagonal. Check a finite horizontal sweep against the unrotated rectangle. |
| `pcb_rounded_rect_pad` | 18 bytes | Compare axial sweeps with the inset rectangle and test the circular limit just outside its curved boundary. |
| `pcb_via_fabrication` | 10 bytes | Check stack bounds, transition permissions, drill intent, annular ring and aspect ratio. A proved violation takes precedence over missing intent. |
| `hyperreal_representations` | 0 bytes | Check squared edge lengths and both signed face areas by strict comparison. The first two optional bytes choose side length, starting corner and traversal. |

For the four 18-byte pad targets, byte 255 selects layer seven. Switching
layers wraps to zero. The grid comparisons use doubled distances to retain
half-unit radii. Touching different nets on one layer is a short. Separated
copper meets a rule at exact equality.

The `schedule_equivalence` target exercises the public lookahead planner and
certifier on one to six connected line segments. It uses an axis-aligned or
3–4–5 basis, caller feed ceilings, corner radii, a global speed cap and a
constant acceleration limit. At each node it checks the minimum of every
local squared-speed ceiling plus twice the acceleration times the distance
from that ceiling. Taking the minimum over preceding nodes checks the forward
pass. A full-route minimum checks the final schedule. The certifier replays
the planned feeds and must return the same per-row proof statuses. It then
replays one edited feed against independently computed span and corner
residuals. The target repeats these checks on the reversed route.

From the Hyperpath crate directory, run the deterministic matrix and retained
seeds, or start a bounded fuzz campaign. The first corpus directory is
writable so libFuzzer keeps generated inputs outside the retained seeds. The
Linux qualification build uses linker compression to retain its DWARF debug
information within the test executable’s size budget.

```sh
cargo test --locked --test schedule_equivalence
mkdir -p fuzz/corpus/schedule_equivalence
RUSTFLAGS="-C link-arg=-Wl,--compress-debug-sections=zlib" \
  cargo +nightly fuzz run --fuzz-dir fuzz schedule_equivalence \
  fuzz/corpus/schedule_equivalence fuzz/seeds/schedule_equivalence -- -max_len=15 -runs=10000
```

From the Hyperpath directory, run `cargo test --locked -p hyperpath --test bezier_cells`
to replay the Bézier inputs and the exact area, incidence and nesting tests.
Run the complete fuzz target on the retained inputs with
`cargo +nightly fuzz run --fuzz-dir fuzz bezier_arrangement fuzz/seeds/bezier_arrangement/*`.

The first 18 bytes choose a split in tenths, signed grid controls and a conic
weight from 0 through 15. The original all-zero input checks rejection of a
point line and an empty edge set for a constant conic. Other inputs close a
cubic at the end or at the split, start a conic return at an endpoint, and
split a cubic where its first two derivatives vanish. The integration
tests also sweep all nine splits in both directions. Each fuzz invocation
with enough input adds fixed overlap, represented-root, contact and
loop-role checks.
