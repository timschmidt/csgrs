// Run in a separate Node process with --wasm-max-mem-pages=1024.
// Keep the same generated module alive across each refusal and retry.
const assert = require("node:assert/strict");
const path = require("node:path");

// Never submit a large operation unless the engine enforces the 64 MiB cap.
const memory = new WebAssembly.Memory({ initial: 1 });
assert.throws(() => memory.grow(1024), RangeError);
const { CurveRegionJs, GeometryCertaintyJs } = require(path.resolve(process.argv[2]));
// The pairs of native scalars fit wasm32's addressable Vec size, but the
// table alone exceeds this process's limit on WebAssembly linear memory.
const samples = 2 ** 22;
const empty = new CurveRegionJs();
const square = CurveRegionJs.square(1);
try {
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
  square.free();
  empty.free();
}
console.log("WASM twist and angular table refusal and recovery passed");
