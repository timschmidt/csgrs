# Hypercurve UI

Hypercurve UI is an unpublished egui application for editing planar curve
fixtures, inspecting modeling operations and sharing scene inputs. Hypercurve
supplies Boolean, offset and stroke operations. The corner fixtures use its
exact curves and regions. The sampled offset views use Geo’s binary64 polygon buffer.

## Views

The Fillets and Chamfers tabs edit 36 corners across five closed paths.
Three smaller paths cross the concave main outline. Even-odd fill retains
the parts outside that outline and removes the parts covered twice. The
fourth smaller path lies entirely inside and forms a hole.
The fixtures use lines, circular arcs, quadratic and cubic Béziers, rational
quadratics, general rational Béziers, polynomial B-splines and NURBS. Each edited
join has incident spans with affine chord parameterizations. The circular arcs
meet their neighbors tangentially.

The remaining views cover single- and multi-polyline Booleans, offset modes,
interactive table/JSON editing, and a stress scene that evaluates corresponding
polygon pairs in batches of eight per frame.

## Run

From this directory, start the native app with

```text
cargo run --manifest-path Cargo.toml
```

For the browser, install the Rust `wasm32-unknown-unknown` target and serve the app with Trunk.

```text
trunk serve index.html
```

If Trunk 0.21 rejects `NO_COLOR=1` in the local environment, run the same
command as `env -u NO_COLOR trunk serve index.html`.

If WebGL loses its context, the demo stops drawing and asks you to reload.
Reloading can discard unsaved edits. To check this behavior, build with
`trunk build --locked --release --public-url /`, copy
`../../../demo-support/browser.html` beside `dist/index.html` and serve
`dist` at the root of a local HTTP server. Open `/browser.html` in a
browser with the `WEBGL_lose_context` extension. It checks drawing,
startup failures and shutdown after context loss.

The repository’s Pages workflow builds the browser app on relevant pushes to
`main` and publishes it under `/hypercurve/`. [Pages workflow](../../../../.github/workflows/pages.yml)

## Editor geometry

The editor stores binary64 handles, weights and bulges. Exact operations lift
finite inputs at their binary rational values. A Boolean result or a corner
preview keeps its exact region and paths in memory across display segmentation.
Editing a control or moving a loop between roles invalidates the affected
snapshot. JSON and shared URLs store editor records. Loading them authors
geometry from the stored coordinates.

A successful Boolean can produce an empty region. It has no loops and
can participate in the next operation. If the Boolean succeeds but its
boundary cannot be displayed, the scene reports the display error.
Cancellation or a resource limit stops the operation without a second
boundary search for diagnostic details.

The Boolean and offset plots fit curves and intersection markers
together. If a constant coordinate is too large for the plot to
pad, the editor centers that axis. Near binary64 range limits it
rescales both axes by the same power of two. Labels and edits use
model units. Panning keeps the current display scale. Double-click
to fit the visible layers again.

A large difference in scale can still make small features disappear.
Display coordinates can underflow or coincide on the binary32 screen.
A label outside the representable model range reads `out of range`.
Fitting the plot leaves the stored coordinates unchanged.

Drag a visible handle with the primary button. If several overlap,
the first in operand, material-before-hole, loop and table order wins.
Use the table to reach a covered handle. Both copies of a joint move
together, including the seam of a closed wire. Other controls at the
same position stay put. Drag away from handles to pan. A Boolean
result view only pans.

Each move uses the total screen displacement from the start of the
drag. If the new coordinates or either incident segment cannot be
constructed, the controls show an error and the wire keeps its last
accepted position. Continue dragging to retry. A valid move can still
create a self-intersection or make a later operation fail.

A rational quadratic stores all three signed weights. They may share
a new scale when the source weights overflow or underflow binary64.
For example, scaling `(1, 2, 1)` by 2⁻¹²⁰⁰ still gives an editable
curve with weights `(0.5, 1, 0.5)`. Projection checks the denominator
on the whole unit interval before and after rounding. A pole in either
chart prevents export of that path. The rounded geometry can still
move relative to neighboring curves.

JSON wires include both control lists, the closure flag and the hole
flag. Shared URLs include both corner amounts, the stress workload
and all three segmentation settings. Missing required fields fail
decoding. An invalid URL opens the built-in scenes.

The table and JSON tabs check the full draft on Apply. A failure
leaves the live scene and both drafts available for correction.
Cancel in the table refreshes both drafts from the live scene.
Applying unchanged table controls keeps any exact source. Applying
JSON authors a new wire even when the text is unchanged.

| Editor | JSON object | Wire requirements |
| --- | --- | --- |
| Single offset | One wire | Open or closed |
| Polyline Boolean | `polyline1` and `polyline2` | Two closed wires |
| Multi-offset | `polylines` array | One or more closed rings |

Explicit spans must meet exactly at their stored endpoints,
including the seam of a closed wire. A closed bulge chain uses the
last vertex’s outgoing bulge to return to the first. When converting a
sampled loop to this form, the editor removes one repeated closing
sample. An open path can still end at its starting point. Share and
restore check the same records, including each compound shape’s
material and hole rings. Each shared list or compound operand has
a limit of 256 wires and 16,384 handles. Adjacent primitives count
their common endpoint twice. Admission leaves winding, operation
preconditions and finite screen projection to their consumers.

A circular arc uses its directed bulge or one computed from its exact
radii and chord. A full turn uses two editable semicircles. If distinct
endpoints round to one position, a visible sweep midpoint can still
split the display into two arcs. Unchanged controls keep the original
path and parameterization in memory. Individual display samples can
still coincide. Nonfinite samples suppress the whole plot item.

The display offset samples each complete wire before buffering it. A rational
quadratic needs a finite chart across the full parameter interval. Invalid
weights, unresolved chart bounds and nonfinite samples produce diagnostics.
For a single closed wire, positive distance is to the left of its original
sampled traversal. The signed-area estimate uses coordinates relative to the
sample bounds to reduce cancellation far from the origin.

For a compound preview, each wire first selects its even-odd interior on a
common overlay grid. Each material wire contributes +1 there and each hole
contributes −1. Positive total depth selects the region, so an island inside
a hole survives and overlapping material wires each count. The editor uses
the hole marker or clockwise display traversal to place a source wire in the
hole list. These inferred roles apply only to the preview. A hole can
be so thin that its two sides round to the same position and the
sampled area vanishes. Exact compound Booleans use explicit roles.
Positive offset distance erodes the resulting material.
Each repeated step buffers the entire preceding polygon set, including holes
and disconnected components. The plot draws the loops of each generation
together and stops at the first empty result. Its straight chords and
intersection markers describe the sampled preview. An unrepresentable overlay
span or grid scale produces a diagnostic.

When a closed wire has too few distinct samples to form a ring, the single-wire
scene attempts the native offset on its retained or authored source. Open
Outline uses round caps and a half-width of at least 0.001 model units,
even at zero offset. It rejects nonfinite distances before taking the
absolute value and applying that minimum. Native offsets and outlines
keep their exact regions for subsequent operations.
The editor can display a retained curve as a line or circular arc when the
kernel proves that it covers the complete oriented segment.

## Validation

```text
cargo test --manifest-path Cargo.toml
cargo clippy --manifest-path Cargo.toml --all-targets -- -D warnings
trunk build index.html --release
```

The app is `publish = false` and follows Hypercurve's Apache-2.0 license.
