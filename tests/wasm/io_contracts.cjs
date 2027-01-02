// Real generated bindings; independent geometry and exception contracts.
// Distinguishes local validation of binary32 imports from their finite source
// values, and checks ordinary host diagnostics after native handle disposal.
const assert = require("node:assert/strict");
const { test } = require("node:test");
const path = require("node:path");
const { MeshJs, CurveRegionJs, Vector3Js, GeometryCertaintyJs } = require(path.resolve(process.argv[2]));
const encoder = new TextEncoder();

/** Run a synchronous test with cleanup of registered handles, including assertion/exception paths. */
function scoped(name, operation) {
  test(name, () => {
    const owned = [];
    /** Register a handle for reverse-order cleanup. */
    const keep = (value) => { owned.push(value); return value; };
    /** Require and remove one registration before its handle is consumed or freed. */
    const remove = (value) => {
      const slot = owned.indexOf(value);
      assert.notEqual(slot, -1);
      owned.splice(slot, 1);
    };
    /** Consume a registered result and register its returned mesh. */
    const takeMesh = (result) => { remove(result); return keep(result.intoMesh()); };
    /** Explicitly free one registered handle without leaving a stale cleanup entry. */
    const release = (value) => { remove(value); value.free(); };
    try { operation({ keep, takeMesh, release }); }
    finally { for (const value of owned.reverse()) value.free(); }
  });
}

/** Require a thrown failure and no returned geometry; free an unexpected successful native handle. */
function capture(operation) {
  let value;
  try { value = operation(); }
  catch (error) { assert.equal(value, undefined); return error; }
  if (value && typeof value.free === "function") value.free();
  assert.fail("failed operation returned an apparently successful value");
}

/** Require the invalid_input modeling category and nonempty diagnostic on a host Error. */
function geometryError(error) {
  assert.ok(error instanceof Error);
  assert.equal(error.name, "GeometryError");
  assert.equal(error.code, "invalid_input");
  assert.ok(error.message.length > 0);
}

/** Require an STL-tagged host IO Error with the expected discriminant and no native free method. */
function ioError(error, code) {
  assert.ok(error instanceof Error);
  assert.equal(error.name, "GeometryIoError");
  assert.equal(error.code, code);
  assert.equal(error.format, "STL");
  assert.ok(error.message.length > 0);
  assert.equal(typeof error.free, "undefined");
}

/** Run one synchronous export with inherited fields, restoring even on throw. */
function inherited(prototype, names, operation, field = { value: "inherited", writable: false }) {
  const saved = names.map((name) => [name, Object.getOwnPropertyDescriptor(prototype, name)]);
  try {
    for (const name of names) {
      Object.defineProperty(prototype, name, { ...field, configurable: true });
    }
    return operation();
  } finally {
    for (const [name, descriptor] of saved) {
      if (descriptor) Object.defineProperty(prototype, name, descriptor);
      else delete prototype[name];
    }
  }
}

/** Check the same own, enumerable data fields that ordinary assignment would create. */
function ownFields(object, names) {
  for (const name of names) {
    assert.deepEqual(Object.getOwnPropertyDescriptor(object, name),
      { value: object[name], writable: true, enumerable: true, configurable: true }, name);
  }
}

scoped("mesh display arrays and native corners survive inherited fields", ({ keep }) => {
  const cube = keep(MeshJs.cube(1));
  const fields = ["positions", "normals", "indices"];
  const arrays = inherited(Object.prototype, fields, () => cube.toArrays());
  ownFields(arrays, fields);
  assert.deepEqual(arrays.positions, inherited(Object.prototype, fields, () => cube.positions()));
  assert.equal(arrays.positions.length, 24);
  assert.equal(arrays.normals.length, 24);
  assert.equal(arrays.indices.length, 36);
  const bounds = inherited(Object.prototype, ["min", "max"], () => cube.boundingBox());
  for (const point of [bounds.min, bounds.max]) if (point) keep(point);
  ownFields(bounds, ["min", "max"]);
  assert.deepEqual([bounds.min.x, bounds.min.y, bounds.min.z], [0, 0, 0]);
  assert.deepEqual([bounds.max.x, bounds.max.y, bounds.max.z], [1, 1, 1]);
});

scoped("display records keep local receipts under both policies", ({ keep }) => {
  const squareResult = CurveRegionJs.square(1, false);
  assert.equal(squareResult.certainty, GeometryCertaintyJs.Certified);
  const square = keep(squareResult.intoRegion());
  for (const policy of [false, true]) {
    const fields = ["certainty", "approximate512Consumed"];
    for (const result of inherited(Object.prototype, fields,
      () => [square.toArrays(policy), square.toRegionProfiles(policy)])) {
      ownFields(result, fields);
      assert.equal(result.certainty, GeometryCertaintyJs.Certified);
      assert.equal(result.approximate512Consumed, false);
    }
  }
});

scoped("inherited accessors cannot intercept a receipt", ({ keep }) => {
  const squareResult = CurveRegionJs.square(1, false);
  assert.equal(squareResult.certainty, GeometryCertaintyJs.Certified);
  const square = keep(squareResult.intoRegion());
  let calls = 0;
  const result = inherited(Object.prototype, ["certainty"], () => square.toArrays(false),
    { get() { calls++; }, set() { calls++; } });
  assert.equal(calls, 0);
  ownFields(result, ["certainty"]);
  assert.equal(result.certainty, GeometryCertaintyJs.Certified);
});

scoped("nested profile fields survive reimport with a hole", ({ keep }) => {
  const material = [[0, 0], [3, 0], [3, 3], [0, 3], [0, 0]];
  const holes = [[[1, 1], [1, 2], [2, 2], [2, 1], [1, 1]]];
  const region = keep(CurveRegionJs.fromRegionProfiles([{ material, holes }], false).intoRegion());
  const result = inherited(Object.prototype, ["profiles", "material", "holes"],
    () => region.toRegionProfiles(false));
  ownFields(result, ["profiles"]);
  ownFields(result.profiles[0], ["material", "holes"]);
  assert.deepEqual(result.profiles, [{ material, holes }]);
  const restored = keep(CurveRegionJs.fromRegionProfiles(result.profiles, false).intoRegion());
  assert.equal(keep(restored.classifyXY(0.5, 0.5, false)).value, true);
  assert.equal(keep(restored.classifyXY(1.5, 1.5, false)).value, false);
});

scoped("exported quaternion components remain usable with inherited names", ({ keep }) => {
  const axis = keep(new Vector3Js(1, 0, 0));
  const fields = ["w", "x", "y", "z"];
  const q = inherited(Object.prototype, fields, () => axis.rotationBetween(axis));
  ownFields(q, fields);
  assert.deepEqual(q, { w: 1, x: 0, y: 0, z: 0 });
  const rotated = keep(axis.rotateQuaternion(q.w, q.x, q.y, q.z));
  assert.deepEqual([rotated.x, rotated.y, rotated.z], [1, 0, 0]);
});

scoped("typed failures retain their own codes and nested cause", () => {
  const fields = ["name", "code", "format", "cause", "ioKind"];
  const invalid = capture(() => inherited(Error.prototype, fields,
    () => MeshJs.fromArrays(new Float64Array(2), new Uint32Array())));
  geometryError(invalid);
  ownFields(invalid, ["name", "code"]);
  const error = capture(() => inherited(Error.prototype, fields,
    () => MeshJs.fromSTL(encoder.encode("not an STL"))));
  ioError(error, "std_io");
  ownFields(error, fields);
  assert.ok(error.cause instanceof Error);
  ownFields(error.cause, ["name"]);
  assert.equal(error.cause.name, "IoError");
});

/** Admit one raw indexed triangle without requiring closed-solid topology. */
function triangle(points) {
  return MeshJs.fromArrays(Float64Array.from(points.flat()), Uint32Array.from([0, 1, 2]));
}

/** Check exact finite corner values, outward axis faces, geometric edge pairing and normalized six-volume. */
// Mapping the known side values to 0/1 keeps this fixture's combinatorial and
// volume arithmetic integral; it does not independently certify arbitrary mesh embedding.
function assertCube(mesh, side) {
  assert.ok(side > 0 && Number.isFinite(side));
  const arrays = mesh.toArrays();
  const points = [];
  for (let offset = 0; offset < arrays.positions.length; offset += 3) {
    points.push(Array.from(arrays.positions.slice(offset, offset + 3), (coordinate) => {
      assert.ok(coordinate === 0 || coordinate === side);
      return coordinate === 0 ? 0 : 1;
    }));
  }
  assert.equal(new Set(points.map((point) => point.join(","))).size, 8);
  assert.equal(arrays.indices.length, 36);
  const edges = new Map();
  let sixVolume = 0;
  for (let offset = 0; offset < arrays.indices.length; offset += 3) {
    const [a, b, c] = Array.from(arrays.indices.slice(offset, offset + 3), (index) => {
      assert.ok(index < points.length);
      return points[index];
    });
    const u = b.map((v, i) => v - a[i]), v = c.map((v, i) => v - a[i]);
    const normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    assert.ok([0, 1, 2].some((axis) =>
      a[axis] === b[axis] && b[axis] === c[axis]
      && (a[axis] === 0 ? normal[axis] < 0 : normal[axis] > 0)));
    sixVolume += a[0] * (b[1] * c[2] - b[2] * c[1])
      + a[1] * (b[2] * c[0] - b[0] * c[2])
      + a[2] * (b[0] * c[1] - b[1] * c[0]);
    for (const [left, right] of [[a, b], [b, c], [c, a]]) {
      const l = left.join(","), r = right.join(",");
      assert.notEqual(l, r);
      const key = l < r ? `${l}|${r}` : `${r}|${l}`;
      const record = edges.get(key) || { uses: 0, winding: 0 };
      record.uses++;
      record.winding += l < r ? 1 : -1;
      edges.set(key, record);
    }
  }
  assert.equal(sixVolume, 6);
  assert.ok([...edges.values()].every(({ uses, winding }) => uses === 2 && winding === 0));
}

scoped("array length failures retain the invalid-input category", () => {
  for (const [positions, indices] of [ [[0, 0], []], [[0, 0, 0], [0]], [[], [0, 0]] ]) {
    geometryError(capture(() => MeshJs.fromArrays(Float64Array.from(positions), Uint32Array.from(indices))));
  }
});

scoped("typed mesh inputs reject coercion, detached storage and synthetic tags", () => {
  const position = Float64Array.of(0, 0, 0);
  const face = Uint32Array.of(0, 0, 0);
  for (const indices of [
    [2 ** 32, 0, 0], Float64Array.of(0.5, 0, 0), new Int32Array(3),
    new Proxy(face, {}), { length: 3, [Symbol.toStringTag]: "Uint32Array" },
  ]) {
    geometryError(capture(() => MeshJs.fromArrays(position, indices)));
  }
  for (const positions of [["1", false, null], new Float32Array(3), new DataView(new ArrayBuffer(24))]) {
    geometryError(capture(() => MeshJs.fromArrays(positions, face)));
  }
  for (const view of [new Float64Array(3), new Uint32Array(3)]) {
    structuredClone(view.buffer, { transfer: [view.buffer] });
    geometryError(capture(() => view instanceof Float64Array
      ? MeshJs.fromArrays(view, new Uint32Array()) : MeshJs.fromArrays(position, view)));
  }
});

scoped("import uses live view extents across realms and copies only the selected rows", ({ keep, release }) => {
  const { runInNewContext } = require("node:vm");
  const points = runInNewContext("Float64Array.of(NaN,0,0,0,2,0,0,0,1,0,NaN).subarray(1,10)");
  const face = runInNewContext("Uint32Array.of(9,0,1,2,9).subarray(1,4)");
  for (const view of [points, face]) {
    Object.defineProperty(view, "length", { value: 0 });
    Object.defineProperty(view, Symbol.toStringTag, { value: "Other" });
    Object.defineProperty(view, "values", { get() { throw new Error("shadow"); } });
  }
  const mesh = keep(MeshJs.fromArrays(points, face));
  points.fill(NaN);
  face.fill(99);
  const snapshot = mesh.toArrays();
  const positions = mesh.positions(), indices = mesh.indices(), normals = mesh.normals();
  snapshot.positions.fill(9);
  snapshot.indices.fill(9);
  snapshot.normals.fill(9);
  const again = mesh.toArrays();
  release(mesh);
  assert.deepEqual(positions, Float64Array.of(0,0,0,2,0,0,0,1,0));
  assert.deepEqual(indices, Uint32Array.of(0,1,2));
  assert.deepEqual(normals, Float64Array.of(0,0,1,0,0,1,0,0,1));
  assert.deepEqual(again, { positions, indices, normals });
});

scoped("display handles unused, collapsed and cancelling directions explicitly", ({ keep }) => {
  const rows = Float64Array.of(0,0,0,1,0,0,0,1,0,2,2,2);
  for (const faces of [[], [0,0,1], [0,1,2,2,1,0]]) {
    const mesh = keep(MeshJs.fromArrays(rows, Uint32Array.from(faces)));
    assert.deepEqual(mesh.normals(), new Float64Array(rows.length));
    assert.deepEqual(mesh.toArrays().positions, rows);
    assert.deepEqual(mesh.indices(), Uint32Array.from(faces));
  }
});

scoped("nearly opposite faces retain a display direction after cancellation", ({ keep }) => {
  const faces = Uint32Array.of(0,1,2,0,1,3);
  for (const tilt of [2 ** -600, -3 * 2 ** -540, Number.MIN_VALUE]) {
    // The two equal-length face normals have opposite Z and identical Y.
    const rows = Float64Array.of(0,0,0, 1,0,0, 0,1,-tilt, 0,-1,-tilt);
    const mesh = keep(MeshJs.fromArrays(rows, faces));
    const y = Math.sign(tilt);
    const expected = Float64Array.of(0,y,0, 0,y,0, 0,tilt,1, 0,tilt,-1);
    assert.deepEqual(mesh.normals(), expected);
    assert.deepEqual(mesh.toArrays(), { positions: rows, normals: expected, indices: faces });
    assert.deepEqual(mesh.positions(), rows);
  }
});

scoped("array nonfinite failures retain the invalid-input category", () => {
  for (const value of [NaN, Infinity, -Infinity]) {
    geometryError(capture(() => MeshJs.fromArrays(Float64Array.from([value, 0, 0]), new Uint32Array())));
  }
});

scoped("array index failures retain the invalid-input category", () => {
  for (const index of [1, 0xffffffff]) {
    geometryError(capture(() => MeshJs.fromArrays(Float64Array.from([0, 0, 0]), Uint32Array.from([0, 0, index]))));
  }
});

scoped("binary projection collapse retains typed format detail", ({ keep }) => {
  const unit = keep(MeshJs.cube(1));
  const collapsed = keep(unit.translate(2 ** 24, 0, 0));
  const collinear = keep(triangle([[0, 0, 0], [1, 1, 0], [2, 2 + 2 ** -25, 0]]));
  for (const mesh of [collapsed, collinear, collapsed]) {
    const error = capture(() => mesh.toSTLBinary());
    ioError(error, "geometry");
    assert.equal(error.detail, "degenerate triangle after binary32 projection");
  }
});

scoped("binary overflow retains coordinate field and target", ({ keep }) => {
  const mesh = keep(triangle([[0, 0, 0], [1e50, 0, 0], [0, 1, 0]]));
  const error = capture(() => mesh.toSTLBinary());
  ioError(error, "unrepresentable_coordinate");
  assert.equal(error.field, "vertex x");
  assert.equal(error.target, "f32");
});

scoped("ASCII export failure retains typed format detail", ({ keep }) => {
  const mesh = keep(triangle([[0, 0, 0], [0, 0, 0], [0, 0, 0]]));
  const error = capture(() => mesh.toSTLASCII());
  ioError(error, "geometry");
  assert.equal(error.detail, "degenerate triangle after finite format projection");
});

scoped("successful exports and recovery remain unchanged", ({ keep }) => {
  const cube = keep(MeshJs.cube(1));
  const bytes = cube.toSTLBinary();
  assert.equal(bytes.length, 684);
  assert.equal(new DataView(bytes.buffer, bytes.byteOffset).getUint32(80, true), 12);
  assert.match(cube.toSTLASCII(), /^solid mesh\n/);
  const wrong = keep(cube.translate(2 ** 24, 0, 0));
  capture(() => wrong.toSTLBinary());
  assert.deepEqual(cube.toSTLBinary(), bytes);
  assertCube(cube, 1);
});

scoped("canonical empty native imports compose", ({ keep, takeMesh }) => {
  const cube = keep(MeshJs.cube(1));
  for (const bytes of [new Uint8Array(84), encoder.encode("solid empty\nendsolid empty\n")]) {
    const empty = keep(MeshJs.fromSTL(bytes));
    assert.equal(empty.vertexCount(), 0);
    assert.equal(empty.triangleCount(), 0);
    const outcome = keep(empty.unionWithContext(cube, false));
    assert.equal(outcome.certainty, GeometryCertaintyJs.Certified);
    assertCube(takeMesh(outcome), 1);
  }
});

scoped("both native STL encodings reimport and compose at ordinary and tiny scales", ({ keep, takeMesh }) => {
  const empty = keep(new MeshJs());
  for (const side of [0.25, 1.1, 2 ** -70]) {
    const source = keep(MeshJs.cube(side));
    for (const binary of [true, false]) {
      const bytes = binary ? source.toSTLBinary() : encoder.encode(source.toSTLASCII());
      const input = bytes.slice();
      const restored = keep(MeshJs.fromSTL(input));
      input.fill(0); // Imported geometry owns its data independently of the JS bytes.
      const projectedSide = Math.fround(side);
      assertCube(restored, projectedSide);
      if (side === 1.1) assert.notEqual(projectedSide, side);
      const outcome = keep(restored.unionWithContext(empty, false));
      assert.equal(outcome.certainty, GeometryCertaintyJs.Certified);
      const composed = takeMesh(outcome);
      assertCube(composed, projectedSide);
      const cut = keep(composed.differenceWithContext(composed, false));
      assert.equal(cut.certainty, GeometryCertaintyJs.Certified);
      const removed = takeMesh(cut);
      assert.equal(removed.vertexCount(), 0);
      assert.equal(removed.triangleCount(), 0);
      const recovered = keep(removed.unionWithContext(source, false));
      assert.equal(recovered.certainty, GeometryCertaintyJs.Certified);
      assertCube(takeMesh(recovered), side);
    }
  }
});

scoped("malformed bytes retain the parser IO category", () => {
  const error = capture(() => MeshJs.fromSTL(encoder.encode("not an STL")));
  ioError(error, "std_io");
  assert.equal(typeof error.ioKind, "string");
  assert.ok(error.ioKind.length > 0);
  assert.ok(error.cause instanceof Error);
});

scoped("nonfinite STL coordinates remain malformed input", ({ keep }) => {
  const bytes = keep(MeshJs.cube(1)).toSTLBinary();
  for (const value of [NaN, Infinity, -Infinity]) {
    const invalid = bytes.slice();
    new DataView(invalid.buffer, invalid.byteOffset).setFloat32(96, value, true);
    const error = capture(() => MeshJs.fromSTL(invalid));
    ioError(error, "malformed_input");
    assert.match(error.detail, /STL vertex/);
  }
});

scoped("invalid STL topology retains its validation cause after disposal", ({ keep, release }) => {
  const cube = keep(MeshJs.cube(1));
  const valid = cube.toSTLBinary();
  const open = new Uint8Array(valid.length - 50);
  open.set(valid.subarray(0, 84));
  open.set(valid.subarray(134), 84);
  new DataView(open.buffer).setUint32(80, 11, true);
  const face = keep(triangle([[0, 0, 0], [1, 0, 0], [0, 1, 0]]));
  const saved = [];
  for (const bytes of [open, encoder.encode(face.toSTLASCII())]) {
    const error = capture(() => MeshJs.fromSTL(bytes));
    ioError(error, "construction");
    geometryError(error.cause);
    saved.push([error, error.message, error.cause.message]);
  }
  release(cube);
  release(face);
  assertCube(keep(MeshJs.fromSTL(valid)), 1);
  for (const [error, message, causeMessage] of saved) {
    ioError(error, "construction");
    geometryError(error.cause);
    assert.equal(error.message, message);
    assert.equal(error.cause.message, causeMessage);
  }
});
