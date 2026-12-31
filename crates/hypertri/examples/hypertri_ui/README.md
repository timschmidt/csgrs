# Hypertri UI

This unpublished egui application lets you edit finite binary64 coordinates and
inspect Hypertri's triangulations. Select a tab to choose the operation.

| Tab | Input and result |
| --- | --- |
| Earcut Polygon | Drag ring vertices or click to append to the exterior. The presets include a concavity, a hole and nearly collinear edges. |
| Delaunay Points | Move or add sites in a point cloud, a perturbed grid or a nearly cocircular configuration. |
| Constrained CDT | Move sites in an indexed segment graph. The plot distinguishes requested constraints from protected subsegments and shows constructed intersections. |
| Runtime Compare | Compare ear cutting and automatic backend selection on the same fixed holed polygon. Choose the quality policy for the runtime result. |

Hypertri lifts finite binary64 inputs to their exact values. Each successful
operation reports its triangle and vertex counts and whether it consumed the
512-bit approximate predicate fallback. Runtime Compare also names the
selected backend. Results and errors appear below the plot and stay visible
when zooming. If an operation fails, the editor still draws your sites,
indices and requested segments according to the display switches. You can
drag a site to repair the input.

The CDT plot projects the exact output vertices for display. If a projection
fails, the status keeps the operation counts and certainty alongside the
display error. Only the input sites and requested segments remain available
to draw.

In the browser, **Share** copies a URL containing all four editors, the active
tab and the display switches. Loading it restores the binary64 coordinates and
recomputes geometry and certainty. Version-one links admit up to 16,384 points
per editor and 32,768 constraint segments. The transport admits up to 2 MiB of
JSON and 1 MiB of unpadded base64url. A malformed link opens the default scene
and displays the reason.

## Run

From the repository root, start the native window with

```sh
cargo run --locked --manifest-path crates/hypertri/examples/hypertri_ui/Cargo.toml
```

For the browser, run Trunk from this package directory.

```sh
cd crates/hypertri/examples/hypertri_ui
trunk serve --locked
```

## Validation

From this package directory, run

```sh
cargo test --locked
cargo clippy --locked --all-targets -- -D warnings
cargo doc --locked --no-deps --document-private-items
trunk build --locked --release
```

If WebGL loses its context, the demo stops drawing and asks you to reload.
Reloading can discard unsaved edits. To check startup and shutdown in
a browser, build with `trunk build --locked --release
--public-url /`, copy `../../../demo-support/browser.html` beside
`dist/index.html`, and serve `dist` at the root of a local HTTP server.
Open `/browser.html` in a browser with the `WEBGL_lose_context` extension.
It checks drawing, startup failures and shutdown after context loss.

This package follows Hypertri's Apache-2.0 license.
