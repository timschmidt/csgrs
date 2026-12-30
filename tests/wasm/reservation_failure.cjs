// Run in a separate Node process with --wasm-max-mem-pages=1024.
// Keep the same generated module alive across each refusal and retry.
const assert = require("node:assert/strict");
const path = require("node:path");

// Never submit a large operation unless the engine enforces the 64 MiB cap.
const memory = new WebAssembly.Memory({ initial: 1 });
assert.throws(() => memory.grow(1024), RangeError);
const { CurveRegionJs, GeometryCertaintyJs, MeshJs, Point3Js } = require(path.resolve(process.argv[2]));
// The native point table alone exceeds the cap, while the index case
// also exceeds it in encoded form. Neither may trap in the generated glue.
for (const attempt of [
  () => MeshJs.fromArrays(new Float64Array(3 * 2 ** 20), Uint32Array.of(0, 0, 0)),
  () => MeshJs.fromArrays(Float64Array.of(0, 0, 0), new Uint32Array(3 * 2 ** 23)),
]) {
  assert.throws(attempt, error => error.name === "GeometryError" && error.code === "resource_unavailable");
  const retry = MeshJs.fromArrays(Float64Array.of(0,0,0,1,0,0,0,1,0), Uint32Array.of(0,1,2));
  try {
    assert.deepEqual(retry.indices(), Uint32Array.of(0,1,2));
    assert.deepEqual(retry.normals(), Float64Array.of(0,0,1,0,0,1,0,0,1));
  } finally { retry.free(); }
}
console.log("WASM mesh row refusal and recovery passed");

// One 36 MiB native table fits. Copying the same rows into a second
// allocation used to trap during publication. The degenerate faces are
// valid raw input. These checks make no closed-surface claim.
const retainedFaces = 3 * 2 ** 20;
const retained = MeshJs.fromArrays(Float64Array.of(1, 2, 3), new Uint32Array(3 * retainedFaces));
try {
  assert.equal(retained.triangleCount(), retainedFaces);
  assert.equal(retained.vertexCount(), 1);
  assert.deepEqual(retained.positions(), Float64Array.of(1, 2, 3));
  // The original rows are still live. A second equally sized index
  // buffer cannot fit. A failed export leaves the handle usable.
  for (const exportRows of [() => retained.indices(), () => retained.toArrays()]) {
    assert.throws(exportRows, error =>
      error.name === "GeometryError" && error.code === "resource_unavailable");
    assert.equal(retained.triangleCount(), retainedFaces);
    assert.deepEqual(retained.positions(), Float64Array.of(1, 2, 3));
  }
} finally { retained.free(); }
const retryMesh = MeshJs.fromArrays(Float64Array.of(0,0,0,1,0,0,0,1,0), Uint32Array.of(0,1,2));
try {
  assert.deepEqual(retryMesh.toArrays().indices, Uint32Array.of(0, 1, 2));
} finally { retryMesh.free(); }
console.log("WASM shared mesh publication, refused display and retry passed");

// The pairs of native scalars fit wasm32's addressable Vec size, but the
// table alone exceeds this process's limit on WebAssembly linear memory.
const samples = 2 ** 22;
const empty = new CurveRegionJs();
const squareResult = CurveRegionJs.square(1, false);
assert.equal(squareResult.certainty, GeometryCertaintyJs.Certified);
const square = squareResult.intoRegion();
const polygonResult = CurveRegionJs.regularNgon(64, 1, false);
assert.equal(polygonResult.certainty, GeometryCertaintyJs.Certified);
const polygon = polygonResult.intoRegion();
const shifted = polygon.translate(3, 0, false);
assert.equal(shifted.certainty, GeometryCertaintyJs.Certified);
const offAxis = shifted.intoRegion();
polygon.free();
try {
  // A material with 2^22 pairs, a profile table, a hole table or a sweep
  // path needs more than 64 MiB in WASM. Reserve before fetching any row.
  // Capacity errors must precede indexed reads even on sparse arrays.
  for (const policy of [false, true]) {
    const ring = [[0, 0], [1, 0], [1, 1], [0, 1]];
    const start = new Point3Js(0, 0, 0);
    const end = new Point3Js(0, 0, 2);
    for (const [length, code] of [[samples, "resource_unavailable"], [0xffffffff, "resource_exhausted"]]) {
      let reads = 0;
      const sparse = new Array(length);
      Object.defineProperty(sparse, "0", { get() { reads++; return start; } });
      for (const attempt of [
        () => CurveRegionJs.fromRegionProfiles(sparse, policy),
        () => CurveRegionJs.fromRegionProfiles([{ material: sparse, holes: [] }], policy),
        () => CurveRegionJs.fromRegionProfiles([{ material: ring, holes: sparse }], policy),
        () => CurveRegionJs.fromRegionProfiles([{ material: ring, holes: [sparse] }], policy),
        () => square.sweep(sparse, policy)
      ]) {
        assert.throws(attempt, error =>
          error instanceof Error && error.name === "GeometryError" && error.code === code);
        assert.equal(reads, 0);
        assert.equal(start.z, 0);
      }
    }
    // Preserve the original dense refusal probes as well as sparse preflight.
    assert.throws(() => CurveRegionJs.fromRegionProfiles(
      [{material: new Array(2 ** 20).fill([1, 2]), holes: []}], policy),
      error => error.name === "GeometryError" && error.code === "resource_unavailable");
    assert.throws(() => square.sweep(new Array(samples).fill(start), policy),
      error => error.name === "GeometryError" && error.code === "resource_unavailable");
    assert.equal(start.z, 0);
    const result = CurveRegionJs.fromRegionProfiles([{ material: ring, holes: [] }], policy);
    assert.equal(result.certainty, GeometryCertaintyJs.Certified);
    const region = result.intoRegion();
    try {
      const swept = region.sweep([start, end], policy);
      assert.equal(swept.certainty, GeometryCertaintyJs.Certified);
      const mesh = swept.intoMesh();
      try {
        assert.equal(mesh.vertexCount(), 8);
        assert.equal(mesh.triangleCount(), 12);
      } finally { mesh.free(); }
    } finally { region.free(); }
  }
  for (const approximate of [false, true]) {
    // The five-scalar table has one row for each end of the first
    // interval, then one more for each remaining interval.
    const sections = 2 ** 21;
    const twist = (region, slices) =>
      region.extrudeTwisted(2, 0, 1, 1, slices, approximate);
    for (const region of [empty, square]) {
      for (const slices of [0xffffffff, 0x40000000]) {
        assert.throws(() => twist(region, slices), error =>
          error instanceof Error && error.name === "GeometryError"
          && error.code === "resource_exhausted");
      }
    }
    const blank = twist(empty, sections - 1);
    assert.equal(blank.certainty, GeometryCertaintyJs.Certified);
    const mesh = blank.intoMesh();
    try {
      assert.equal(mesh.boundingBox(), undefined);
    } finally {
      mesh.free();
    }
    assert.throws(() => twist(square, sections - 1), error =>
      error instanceof Error && error.name === "GeometryError"
      && error.code === "resource_unavailable" && error.message.includes(String(sections)));
    const retry = twist(square, 3);
    assert.equal(retry.certainty, GeometryCertaintyJs.Certified);
    const prism = retry.intoMesh();
    try {
      assert.equal(prism.vertexCount(), 16);
      assert.equal(prism.triangleCount(), 28);
    } finally {
      prism.free();
    }
  }
  for (const operation of ["revolve", "revolveSolid"]) {
    for (const approximate of [false, true]) {
      // The angles fit, but 64 off-axis vertices each need 16,384
      // positions. Identify the failed buffer by its required row count.
      const segments = 2 ** 14;
      assert.throws(() => offAxis[operation](360, segments, approximate), error =>
        error instanceof Error && error.name === "GeometryError"
        && error.code === "resource_unavailable" && error.message.includes(String(64 * segments)));
      const restored = offAxis[operation](360, 4, approximate);
      assert.equal(restored.certainty, GeometryCertaintyJs.Certified);
      const surface = restored.intoMesh();
      try {
        assert.equal(surface.vertexCount(), 256);
        assert.equal(surface.triangleCount(), 512);
      } finally {
        surface.free();
      }
      const blank = empty[operation](360, samples, approximate);
      assert.equal(blank.certainty, GeometryCertaintyJs.Certified);
      const mesh = blank.intoMesh();
      try {
        assert.equal(mesh.boundingBox(), undefined);
      } finally {
        mesh.free();
      }
      assert.throws(() => square[operation](360, samples, approximate), error =>
        error instanceof Error && error.name === "GeometryError"
        && error.code === "resource_unavailable" && error.message.includes(String(samples)));
      const retry = square[operation](360, 4, approximate);
      assert.equal(retry.certainty, GeometryCertaintyJs.Certified);
      const result = retry.intoMesh();
      try {
        const { min, max } = result.boundingBox();
        try {
          assert.deepEqual([min.x, min.y, min.z], [-1, 0, -1]);
          assert.deepEqual([max.x, max.y, max.z], [1, 1, 1]);
        } finally {
          min.free();
          max.free();
        }
      } finally {
        result.free();
      }
    }
  }
} finally {
  offAxis.free();
  square.free();
  empty.free();
}
console.log("WASM profile, sweep, twist, angular table and revolution wall refusal and recovery passed");
