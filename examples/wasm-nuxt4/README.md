# Nuxt 4 mesh viewer

This client-side example uses the published **csgrs-js 0.20.1** package.
Vite loads its JavaScript and WebAssembly together. The six pages build
primitives, combine meshes, animate cuts, and extrude or sweep profiles.
Drag to orbit, scroll to zoom, and select **Show Wireframe** to see the
triangulation.

## Run locally

From this directory, with Node.js 24 and Yarn Classic 1.22.22 installed,
run

```sh
yarn install --frozen-lockfile
yarn dev
```

Open the local URL printed by Nuxt. For a production preview, run
`yarn build` followed by `yarn preview`. For static hosting, run
`yarn generate` and serve `.output/public` with WebAssembly MIME support.

## Check the viewer

With the app running, open a second terminal in this directory and run

```sh
DEMO_URL=http://localhost:3000 CHROMIUM=/usr/bin/chromium yarn test
```

Adjust the URL and Chromium executable path to match your machine.
The tests use Playwright Core with an installed browser. They exercise all
six routes, indexed drawing, initial framing, the wireframe toggle, elapsed
times, and animation cleanup on the return home. The times cover model
generation and array export, excluding package loading and rendering.

## Geometry and version limits

The package uses `SketchJs` and `MeshJs.to_arrays()`. The Rust sources
in this checkout expose [`CurveRegionJs`](../../src/wasm/curve_js.rs)
and [`MeshJs.toArrays()`](../../src/wasm/mesh_js.rs) with different
operations and failure contracts. Building a local `pkg/` does not change
what the viewer loads.

The profile page uses `MeshJs.fromSketch` before export because the
published `SketchJs.toArrays()` returns overlapping indices for expanded
triangles. The disk has 32 sides. The viewer converts positions and
normals to binary32 for display. These meshes and render tests provide no
exact-geometry, topology or predicate-certainty guarantees.
