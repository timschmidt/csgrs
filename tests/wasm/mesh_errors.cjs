// Generated Node.js binding witnesses for typed failures, native-handle lifetime,
// canonical empty composition/STL replay and selected membership observations.
const assert = require("node:assert/strict");
const { test } = require("node:test");
const path = require("node:path");
const {
  CurveRegionJs, Matrix4Js, MeshJs, PlaneJs, Point3Js, Vector3Js,
  GeometryCertaintyJs, GeometryQueryStatusJs,
} = require(path.resolve(process.argv[2]));

/** Require a thrown failure with no returned value, freeing an unexpected successful handle. */
function capture(operation) {
  let value;
  try { value = operation(); }
  catch (error) { assert.equal(value, undefined); return error; }
  if (value && typeof value.free === "function") value.free();
  assert.fail("failed operation returned a successful value");
}
/** Require a categorized host-owned GeometryError with text and no native free method. */
function geometryError(error, code) {
  assert.ok(error instanceof Error);
  assert.equal(error.name, "GeometryError");
  assert.equal(error.code, code);
  assert.ok(error.message.length > 0);
  assert.equal(typeof error.free, "undefined");
}
/** Check the invalid input category even when a failed operation could produce empty output. */
function invalid(error) {
  geometryError(error, "invalid_input");
}

test("nonfinite value inputs identify the invalid field", () => {
  for (const bad of [NaN, Infinity, -Infinity]) {
    for (const [field, operation] of [
      ["y", () => new Point3Js(0, bad, 0)],
      ["z", () => new Vector3Js(1, 2, bad)],
      ["matrix", () => new Matrix4Js(...Array(15).fill(0), bad)],
      ["x", () => PlaneJs.FromComponents(0, 0, 0, bad, 0, 0, 0, 1, 0)],
      ["ny", () => PlaneJs.FromNormalComponents(1, bad, 0, 0)],
      ["offset", () => PlaneJs.FromNormalComponents(1, 0, 0, bad)],
    ]) {
      const error = capture(operation);
      invalid(error);
      assert.ok(error.message.includes(field));
    }
  }
});

test("proved zero normals and axes remain invalid under either plane policy", () => {
  const zero = new Vector3Js(0, 0, 0), x = new Vector3Js(1, 0, 0);
  const p = new Point3Js(0, 0, 0);
  try {
    for (const operation of [
      () => zero.normalize(), () => x.rotate(zero, 0), () => zero.rotationBetween(x),
      () => x.rotationBetween(zero), () => x.rotateQuaternion(0, 0, 0, 0),
      () => x.scale(NaN), () => x.rotate(x, Infinity), () => x.rotateQuaternion(1, 0, NaN, 0),
      () => PlaneJs.FromPoints(p, p, p), () => PlaneJs.FromNormal(zero, 0),
    ]) invalid(capture(operation));
    for (const policy of [false, true, false]) {
      const error = capture(() => PlaneJs.FromNormalWithContext(zero, 0, policy));
      invalid(error);
      assert.equal(Object.hasOwn(error, "approximate512Consumed"), false);
      invalid(capture(() => PlaneJs.FromPointsWithContext(p, p, p, policy)));
      invalid(capture(() => PlaneJs.FromComponentsWithContext(0, 0, 0, 1, 1, 1, 2, 2, 2, policy)));
      const result = PlaneJs.FromNormalComponentsWithContext(2 ** -1024, 0, 0, 0, policy);
      assert.equal(result.certainty, GeometryCertaintyJs.Certified);
      const plane = result.intoPlane();
      try {
        const reflection = plane.reflectionMatrixWithContext(policy);
        assert.equal(reflection.certainty, GeometryCertaintyJs.Certified);
        const matrix = reflection.intoMatrix();
        try { assert.deepEqual(Array.from(matrix.toArray()), [-1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]); }
        finally { matrix.free(); }
      } finally { plane.free(); }
    }
  } finally { p.free(); x.free(); zero.free(); }
});

test("symbolic nonzero vectors keep undecided status through strict and terminal calls", () => {
  const handles = [], diagnostics = [];
  const keep = value => { handles.push(value); return value; };
  try {
    const x = keep(new Vector3Js(1, 0, 0)), z = keep(new Vector3Js(0, 0, 1));
    const composed = keep(keep(x.rotate(z, 1)).rotate(z, 2)), direct = keep(x.rotate(z, 3));
    // Equal by the angle addition law. The added component survives in native arithmetic.
    const residual = keep(keep(composed.subtract(direct)).cross(x));
    const normal = keep(residual.add(keep(z.scale(2 ** -1024))));
    for (const operation of [
      () => normal.normalize(), () => normal.angle(x), () => x.rotate(normal, 1),
      () => normal.rotationBetween(x), () => normal.isOrthogonal(z),
      () => composed.equals(direct), () => PlaneJs.FromNormal(normal, 0),
    ]) diagnostics.push(capture(operation));
    for (const policy of [false, true, false]) {
      const error = capture(() => PlaneJs.FromNormalWithContext(normal, 0, policy));
      diagnostics.push(error);
      assert.equal(Object.hasOwn(error, "approximate512Consumed"), policy);
      if (policy) assert.equal(error.approximate512Consumed, true);
    }
  } finally { for (const handle of handles.reverse()) handle.free(); }
  for (const error of diagnostics) geometryError(error, "undecided");
});

test("native bounds retain noncollinear points beyond the binary64 view", () => {
  const handles = [];
  const keep = value => { handles.push(value); return value; };
  const corner = mesh => keep(keep(mesh.boundingBoxWithContext(false)).min);
  try {
    // A single stored point suffices for bounds. In degrees, 10 + 20 = 30.
    const seed = keep(MeshJs.fromArrays(Float64Array.of(1,0,0), Uint32Array.of(0,0,0)));
    const direct = keep(seed.rotate(0, 0, 30));
    const composed = keep(keep(seed.rotate(0, 0, 10)).rotate(0, 0, 20));
    const a = corner(direct), b = corner(keep(direct.translate(1, 0, 0)));
    const c = corner(keep(composed.translate(0, 2 ** -1024, 0)));
    // The oriented XY determinant is exactly 2^-1024.
    for (const policy of [false, true, false]) {
      const error = capture(() => PlaneJs.FromPointsWithContext(a, b, c, policy));
      geometryError(error, "undecided");
      assert.equal(Object.hasOwn(error, "approximate512Consumed"), policy);
      if (policy) assert.equal(error.approximate512Consumed, true);
      else assert.match(error.message, /RealRefinement/);
    }
  } finally { for (const handle of handles.reverse()) handle.free(); }
});

test("rotated vectors retain exact angle endpoints and the selected half turn", () => {
  const x = new Vector3Js(1, 0, 0), z = new Vector3Js(0, 0, 1);
  const a = x.rotate(z, 1), scaled = a.scale(2), opposite = scaled.reverse();
  try {
    assert.equal(a.angle(scaled), 0);
    assert.equal(a.angle(opposite), Math.PI);
    const q = a.rotationBetween(opposite);
    assert.equal(q.w, 0);
    assert.equal(Math.abs(q.x), 0);
    assert.equal(Math.abs(q.y), 0);
    assert.equal(q.z, -1);
    const rotated = a.rotateQuaternion(q.w, q.x, q.y, q.z);
    try { assert.equal(rotated.angle(opposite), 0); }
    finally { rotated.free(); }
  } finally { opposite.free(); scaled.free(); a.free(); z.free(); x.free(); }
});

test("malformed profiles and nonfinite sweep inputs throw categorized errors", () => {
  const empty = new CurveRegionJs();
  try {
    for (const policy of [false, true]) {
      for (const operation of [
        () => CurveRegionJs.fromRegionProfiles(null, policy),
        () => CurveRegionJs.fromRegionProfiles([{material: [[0,0],[1,0]], holes: []}], policy),
        () => empty.revolve(NaN, 4, policy), () => empty.revolveSolid(Infinity, 4, policy),
        () => empty.extrudeTwisted(1, 0, 1, -Infinity, 2, policy),
      ]) invalid(capture(operation));
      const material = [[0,0],[2,0],[0,2]];
      const error = capture(() => CurveRegionJs.fromRegionProfiles(
        [{material, holes: [[[0,0],[1,NaN],[0,1]]]}], policy));
      invalid(error);
      assert.match(error.message, /profiles\[0\]\.holes\[0\]\[1\].*y/);
    }
  } finally { empty.free(); }
});
test("profile and sweep array lengths are checked before reading entries", () => {
  const region = new CurveRegionJs();
  try {
    for (const policy of [false, true]) {
      for (const length of [undefined, "0", -1, 0.5, 2 ** 32, Infinity, NaN]) {
        let reads = 0;
        const bad = new Proxy([], {
          get(target, key) {
            if (key === "length") {
              if (length === undefined) throw new Error("unreadable");
              return length;
            }
            reads++;
            return Reflect.get(target, key);
          },
        });
        invalid(capture(() => CurveRegionJs.fromRegionProfiles(bad, policy)));
        invalid(capture(() => region.sweep(bad, policy)));
        assert.equal(reads, 0);
      }
    }
  } finally { region.free(); }
});

test("profile ingress rejects excess ordinates and failed reads without a partial region", () => {
  const triangle = [[0, 0], [2, 0], [0, 2]];
  const good = { material: triangle, holes: [] };
  for (const policy of [false, true]) {
    for (const material of [
      [[0, 0, 9], [2, 0], [0, 2]],
      [[0, 0], new Float64Array([2, 0, 7]), [0, 2]],
      [[0, 0], [2], [0, 2]],
      [[0, 0], ["2", 0], [0, 2]],
      [[0, 0], [2, 0], [2, 0], [0, 2]],
      { *[Symbol.iterator]() { yield [0, 0]; throw new Error("unfinished ring"); } },
    ]) {
      invalid(capture(() => CurveRegionJs.fromRegionProfiles([good, {material, holes: []}], policy)));
    }
    const bad = { get material() { throw new Error("blocked field"); }, holes: [] };
    invalid(capture(() => CurveRegionJs.fromRegionProfiles([bad], policy)));
    const retry = CurveRegionJs.fromRegionProfiles([good], policy);
    assert.equal(retry.certainty, GeometryCertaintyJs.Certified);
    retry.free();
  }
});

test("malformed sweep transfers only the valid prefix and a repeated handle fails", () => {
  const empty = new CurveRegionJs();
  try {
    for (const policy of [false, true]) {
      const first = new Point3Js(0, 0, 0);
      const last = new Point3Js(0, 0, 1);
      const bad = capture(() => empty.sweep([first, {}, last], policy));
      invalid(bad);
      assert.match(bad.message, /path\[1\]/);
      assert.equal(last.z, 1);
      invalid(capture(() => empty.sweep([first, last], policy)));
      assert.equal(last.z, 1);
      invalid(capture(() => empty.sweep([last, last], policy)));
      const retry = empty.sweep([new Point3Js(0,0,0), new Point3Js(0,0,1)], policy);
      assert.equal(retry.certainty, GeometryCertaintyJs.Certified);
      retry.free();
    }
  } finally { empty.free(); }
});

/** Construct an admitted raw buffer containing one open or collinear triangle for downstream rejection. */
function malformed(degenerate = false) {
  return MeshJs.fromArrays(Float64Array.from(degenerate
    ? [0,0,0, 1,0,0, 2,0,0] : [0,0,0, 1,0,0, 0,1,0]), Uint32Array.from([0,1,2]));
}
for (const operation of ["union", "intersection", "difference", "xor"]) {
  test(operation+" retains invalid-input errors for either operand beside empty", () => {
    const empty = new MeshJs();
    try {
      for (const degenerate of [false,true]) {
        const bad = malformed(degenerate);
        try {
          for (const [left,right] of [[bad,empty],[empty,bad]]) {
            invalid(capture(() => left[operation](right)));
            for (const approximate of [false,true]) invalid(capture(() => left[operation+"WithContext"](right,approximate)));
          }
        } finally { bad.free(); }
      }
    } finally { empty.free(); }
  });
}
test("insufficient hull geometry keeps its typed failure for every policy", () => {
  for (const construct of [() => new MeshJs(),() => malformed(),() => malformed(true)]) {
    const mesh = construct();
    try {
      invalid(capture(() => mesh.convexHull()));
      for (const approximate of [false,true]) invalid(capture(() => mesh.convexHullWithContext(approximate)));
    } finally { mesh.free(); }
  }
});
test("generated count documentation preserves operation descriptions without Rust quoting", () => {
  const declarations = require("node:fs").readFileSync(
    path.resolve(path.dirname(process.argv[2]), "csgrs.d.ts"), "utf8");
  assert.doesNotMatch(declarations, /^\s*\* r#*"/m);
  assert.match(declarations, /Splits every triangle into four/);
  assert.match(declarations, /Constructs a regular polygon centered at the origin/);
  assert.match(declarations, /noninteger counts.*invalid_input/);
});
test("matrix argument names and imported values follow one-based row-major order", () => {
  const declarations = require("node:fs").readFileSync(
    path.resolve(path.dirname(process.argv[2]), "csgrs.d.ts"), "utf8");
  const signature = declarations.match(/class Matrix4Js\s*\{[^}]*?constructor\(([^)]*)\)/);
  assert.ok(signature);
  const labels = Array.from({ length: 16 }, (_, i) => `m${1 + Math.floor(i / 4)}${1 + i % 4}`);
  assert.deepEqual(signature[1].split(",").map(p => p.split(":")[0].trim()), labels);
  const coefficients = labels.map(name => Number(name.slice(1)));
  for (const [i, label] of labels.entries()) {
    const bad = coefficients.slice();
    bad.fill(Infinity, i);
    const error = capture(() => new Matrix4Js(...bad));
    invalid(error);
    assert.ok(error.message.includes(label), error.message);
  }
  const matrix = new Matrix4Js(...coefficients);
  try {
    const copy = matrix.toArray();
    assert.deepEqual(Array.from(copy), coefficients);
    copy.fill(0);
    assert.deepEqual(Array.from(matrix.toArray()), coefficients);
  } finally { matrix.free(); }
});
test("geometry counts reach validation without integer truncation or wrapping", () => {
  const cube = MeshJs.cube(1), empty = new MeshJs(), profile = new CurveRegionJs();
  try {
    // Each fractional or wrapped count would otherwise select a small, valid integer.
    const cases = [
      ["levels", n => cube.subdivide(n), 1],
      ["levels", n => empty.subdivide(n), 1],
      ["segments", n => MeshJs.sphere(1, n, 2)],
      ["stacks", n => MeshJs.sphere(1, 3, n)],
      ["segments", n => MeshJs.cylinder(1, 1, n), 3],
      ["segments", n => MeshJs.frustum(1, 0, 1, n)],
      ["segments", n => MeshJs.ellipsoid(1, 2, 3, n, 2)],
      ["stacks", n => MeshJs.ellipsoid(1, 2, 3, 3, n)],
      ["major_segments", n => MeshJs.torus(2, 1, n, 3)],
      ["minor_segments", n => MeshJs.torus(2, 1, 3, n)],
      ["segments", n => CurveRegionJs.circle(1, n, false), 3],
      ["segments", n => CurveRegionJs.ellipse(1, 2, n, false)],
      ["sides", n => CurveRegionJs.regularNgon(n, 1, false)],
      ["points", n => CurveRegionJs.star(n, 2, 1, false)],
      ["segments", n => CurveRegionJs.teardrop(1, 2, n, false)],
      ["segments", n => CurveRegionJs.egg(1, 2, n, false)],
      ["segments", n => CurveRegionJs.heart(1, 2, n, false)],
    ];
    for (const policy of [false, true]) {
      cases.push(
        ["segments", n => profile.revolve(90, n, policy)],
        ["segments", n => profile.revolveSolid(90, n, policy)],
        ["slices", n => profile.extrudeTwisted(1, 0, 1, 1, n, policy)],
        ["segments", n => CurveRegionJs.ring(1, 1, n, policy)],
        ["segments", n => CurveRegionJs.crescent(2, 1, 1, n, policy)],
      );
    }
    for (const [field, call, valid = 8] of cases) {
      for (const count of [valid + 0.5, 2 ** 32 + valid, valid - 2 ** 32,
                           -0.5, Number.MIN_VALUE, NaN, Infinity, -Infinity]) {
        const error = capture(() => call(count));
        invalid(error);
        assert.ok(error.message.startsWith(field + " "), error.message);
        assert.equal(Object.hasOwn(error, "approximate512Consumed"), false);
      }
    }
    // The largest representable count reaches the native empty and overflow paths.
    const unchanged = empty.subdivide(0xffffffff);
    try { assert.ok(unchanged.isEmpty()); }
    finally { unchanged.free(); }
    geometryError(capture(() => cube.subdivide(0xffffffff)), "resource_exhausted");
    const refined = cube.subdivide(1);
    try { assert.equal(refined.triangleCount(), 48); }
    finally { refined.free(); }
    for (const policy of [false, true]) {
      const result = profile.revolve(90, 2, policy);
      assert.equal(result.certainty, GeometryCertaintyJs.Certified);
      const mesh = result.intoMesh();
      try { assert.ok(mesh.isEmpty()); }
      finally { mesh.free(); }
    }
  } finally { profile.free(); empty.free(); cube.free(); }
});
test("zero subdivision fails visibly even for canonical empty geometry", () => {
  for (const construct of [() => new MeshJs(),() => MeshJs.cube(1)]) {
    const mesh = construct();
    try { invalid(capture(() => mesh.subdivide(0))); }
    finally { mesh.free(); }
  }
});
test("mesh diagnostics remain ordinary host errors after all native inputs are freed", () => {
  const bad = malformed(),empty = new MeshJs();
  let error;
  try { error = capture(() => bad.union(empty)); }
  finally { bad.free(); empty.free(); }
  invalid(error);
  assert.ok(error.stack.length > 0);
});
test("successful empty outputs retain certainty and compose through STL reimport", () => {
  const empty = new MeshJs();
  try {
    for (const operation of ["union", "intersection", "difference", "xor"]) {
      for (const approximate of [false,true]) {
        const result = empty[operation+"WithContext"](empty,approximate);
        assert.equal(result.certainty,GeometryCertaintyJs.Certified);
        const mesh = result.intoMesh();
        try {
          assert.equal(mesh.isEmpty(),true);
          assert.deepEqual(Array.from(mesh.toArrays().positions),[]);
          assert.deepEqual(Array.from(mesh.toArrays().indices),[]);
          const imported = MeshJs.fromSTL(mesh.toSTLBinary());
          try {
            const next = imported.unionWithContext(empty,false);
            assert.equal(next.certainty,GeometryCertaintyJs.Certified);
            const consumed = next.intoMesh();
            try { assert.equal(consumed.isEmpty(),true); }
            finally { consumed.free(); }
          } finally { imported.free(); }
        } finally { mesh.free(); }
      }
    }
  } finally { empty.free(); }
});
test("successful membership retains its own query status and consumed certainty", () => {
  const mesh = MeshJs.cube(1);
  try {
    for (const [x,inside] of [[0.5,true],[2,false]]) {
      const point = new Point3Js(x,0.5,0.5);
      try {
        assert.equal(mesh.containsPoint(point),inside);
        for (const approximate of [false,true]) {
          const result = mesh.containsPointWithContext(point,approximate);
          try {
            assert.equal(result.status,GeometryQueryStatusJs.Decided);
            assert.equal(result.value,inside);
            assert.equal(result.certainty,GeometryCertaintyJs.Certified);
          } finally { result.free(); }
        }
      } finally { point.free(); }
    }
  } finally { mesh.free(); }
});

for (const [name, construct] of [
  ["open", () => malformed()],
  ["degenerate", () => malformed(true)],
  ["positions-only", () => MeshJs.fromArrays(Float64Array.from([0,0,0]), new Uint32Array())],
]) {
  test("membership rejects "+name+" input before bounds and boundary shortcuts", () => {
    const mesh = construct();
    try {
      for (const xyz of [[10,10,10],[0,0,0]]) {
        const point = new Point3Js(...xyz);
        try {
          invalid(capture(() => mesh.containsPoint(point)));
          for (const approximate of [false,true,false]) {
            invalid(capture(() => mesh.containsPointWithContext(point,approximate)));
          }
        } finally { point.free(); }
      }
    } finally { mesh.free(); }
  });
}
test("canonical empty membership is a decided certified false", () => {
  const mesh = new MeshJs(), point = new Point3Js(0,0,0);
  try {
    assert.equal(mesh.containsPoint(point),false);
    for (const approximate of [false,true]) {
      const result = mesh.containsPointWithContext(point,approximate);
      try {
        assert.equal(result.status,GeometryQueryStatusJs.Decided);
        assert.equal(result.value,false);
        assert.equal(result.certainty,GeometryCertaintyJs.Certified);
      } finally { result.free(); }
    }
  } finally { point.free(); mesh.free(); }
});
