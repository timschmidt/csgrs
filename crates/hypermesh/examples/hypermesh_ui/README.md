# Hypermesh UI

This unpublished egui application is a visual test and debugging surface for
Hypermesh. It constructs two exact-coordinate cubes, runs the public mesh Boolean
API under `APPROXIMATE_512`, and renders inputs and output through Hypergraphics.

The operation selector covers union, intersection, both directed differences,
and symmetric difference. The side panels expose mesh/display controls and
mesh counts. Each successful solve reports whether its predicates completed with
certified decisions or consumed the approximate terminal.

## Run

From the Hypermesh crate directory, run the native demo with

```sh
cargo run --manifest-path examples/hypermesh_ui/Cargo.toml
```

Serve the WebAssembly demo from the same directory with

```sh
trunk serve examples/hypermesh_ui/index.html
```

The UI and GPU boundaries use finite display coordinates. Hypermesh remains
the authority for topology, predicates, and Boolean results.
If the camera projection fails, the viewport shows a diagnostic. The solved
mesh and its predicate certainty remain available for the next frame.

## Validation

```sh
cargo test --manifest-path examples/hypermesh_ui/Cargo.toml
cargo clippy --manifest-path examples/hypermesh_ui/Cargo.toml --all-targets -- -D warnings
trunk build examples/hypermesh_ui/index.html --release
```

On Linux with a desktop OpenGL EGL device that supports pbuffers, run the
driver-backed allocation, retry, shutdown and pixel regressions with

```sh
cargo test --locked --manifest-path examples/hypermesh_ui/Cargo.toml -- --include-ignored
```

If WebGL loses its context, the demo stops drawing and asks you to reload.
To exercise the built WebGL scene and its error paths, build with
`trunk build --release --locked --public-url /` in this package, copy
`../../../demo-support/browser.html` beside `dist/index.html`, and serve `dist` at the root of
a local HTTP server. Open `/browser.html` in a browser with the
`WEBGL_lose_context` extension. It checks triangle drawing with depth
storage, startup failures and shutdown after context loss.

This package is `publish = false` and follows Hypermesh's Apache-2.0 license.
