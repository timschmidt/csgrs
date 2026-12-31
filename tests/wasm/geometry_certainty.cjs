// Run against wasm-bindgen's actual Node.js output, not a mocked native loader.
// Usage: node tests/wasm/geometry_certainty.cjs target/properties-wasm/csgrs.js
// Covers named receipts, invalid/empty distinctions, transformations, sampled
// modeling, count limits and subsequent operations through generated bindings.
// Membership probes, bounds and triangle counts are fixture witnesses, not a
// complete set-equality, embedding or analytic-source-fidelity proof.
const assert = require("node:assert/strict");
const path = require("node:path");
const wasm = require(path.resolve(process.argv[2] || "target/properties-wasm/csgrs.js"));
const {
  CurveRegionJs, MeshJs, Point3Js, PlaneJs, Matrix4Js, Vector3Js,
  GeometryCertaintyJs: Certainty, GeometryQueryStatusJs: Status,
} = wasm;

// Keep ownership explicit, including exception paths in these checks.
const owned = [];
/** Register an owned native handle for final cleanup; remove it before consuming it. */
const keep = (value) => { owned.push(value); return value; };
/** Require certified decisions before consuming the operation's result. */
function takeCertifiedRegion(outcome) {
  try {
    assert.equal(outcome.certainty, Certainty.Certified);
  } catch (error) {
    outcome.free();
    throw error;
  }
  return keep(outcome.intoRegion());
}
try {
  for (const key of ["scale", "rotate", "transform", "translate", "boundingBox"]) {
    assert.equal(key + "WithContext" in CurveRegionJs.prototype, false);
  }
  assert.equal("CurveBooleanResultJs" in wasm, false);
  assert.equal("containsXY" in CurveRegionJs.prototype, false);
  assert.equal("containsXYWithContext" in CurveRegionJs.prototype, false);
  const empty = keep(new CurveRegionJs());
  const square = takeCertifiedRegion(CurveRegionJs.square(1, false));
  const removal = keep(square.difference(square, false));
  assert.equal(removal.certainty, Certainty.Certified);
  owned.pop();
  const removed = keep(removal.intoRegion());
  for (const source of [empty, removed]) {
    assert.equal(keep(source.classifyXY(1, 0, false)).value, false);
    for (const approximate of [false, true, false]) {
      const query = keep(source.classifyXY(1, 0, approximate));
      assert.equal(query.status, Status.Decided);
      assert.equal(query.value, false);
      assert.equal(query.certainty, Certainty.Certified);
      const bounds = keep(source.boundingBox(approximate));
      assert.equal(bounds.isEmpty, true);
      assert.equal(bounds.certainty, Certainty.Certified);
    }
  }
  const planarPerspective = keep(new Matrix4Js(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1));
  const outOfPlane = keep(new Matrix4Js(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1));
  const zeroWeight = keep(new Matrix4Js(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0));
  for (const source of [empty, square]) {
    for (const [operation, code] of [
      [() => source.scale(0, 1, false), "invalid_input"],
      [() => source.transform(planarPerspective, false), "unsupported"],
      [() => source.transform(outOfPlane, false), "unsupported"],
      [() => source.transform(zeroWeight, false), "unbounded"],
      [() => source.translate(NaN, 0, false), "invalid_input"],
      [() => source.rotate(Infinity, false), "invalid_input"],
      [() => source.scale(1, NaN, false), "invalid_input"],
      [() => source.classifyXY(NaN, 0, false), "invalid_input"],
    ]) {
      assert.throws(operation, (error) => error instanceof Error
        && error.name === "GeometryError" && error.code === code && error.message.length > 0);
    }
    for (const approximate of [false, true]) {
      for (const [operation, code] of [
        [() => source.scale(0, 1, approximate), "invalid_input"],
        [() => source.transform(planarPerspective, approximate), "unsupported"],
        [() => source.transform(outOfPlane, approximate), "unsupported"],
        [() => source.transform(zeroWeight, approximate), "unbounded"],
        [() => source.translate(NaN, 0, approximate), "invalid_input"],
        [() => source.rotate(Infinity, approximate), "invalid_input"],
        [() => source.scale(1, NaN, approximate), "invalid_input"],
        [() => source.classifyXY(0, Infinity, approximate), "invalid_input"],
      ]) {
        assert.throws(operation, (error) => error instanceof Error
          && error.name === "GeometryError" && error.code === code && error.message.length > 0);
      }
    }
  }
  const homogeneousPlanar = keep(new Matrix4Js(4, 0, 17, 2, 0, -6, 19, 4, 0, 0, 0, 0, 0, 0, 23, 2));
  for (const approximate of [false, true]) {
    const outcome = square.transform(homogeneousPlanar, approximate);
    assert.equal(outcome.certainty, Certainty.Certified);
    assert.ok(outcome instanceof wasm.CurveRegionResultJs);
    const normalized = keep(outcome.intoRegion());
    const bounds = keep(normalized.boundingBox(false));
    const minimum = keep(bounds.min), maximum = keep(bounds.max);
    assert.deepEqual([minimum.x, minimum.y, maximum.x, maximum.y], [1, -1, 3, 2]);
    assert.equal(keep(normalized.classifyXY(2, 0, false)).value, true);
    assert.equal(keep(normalized.classifyXY(0, 0, false)).value, false);
    assert.equal(keep(normalized.classifyXY(1, 0, false)).status, Status.Boundary);
    const extrusion = keep(normalized.extrude(2, false));
    assert.equal(extrusion.certainty, Certainty.Certified);
  }
  for (const [construct, code] of [
    [() => CurveRegionJs.square(-1, false), "invalid_input"],
    [() => CurveRegionJs.rectangle(0, -1, false), "invalid_input"],
    [() => CurveRegionJs.circle(0, 2, false), "invalid_input"],
    [() => CurveRegionJs.ellipse(0, -1, 4, false), "invalid_input"],
    [() => CurveRegionJs.rightTriangle(1, -1, false), "invalid_input"],
    [() => CurveRegionJs.regularNgon(2, 1, false), "invalid_input"],
    [() => CurveRegionJs.circle(1, 0xffffffff, false), "resource_exhausted"],
    [() => CurveRegionJs.square(NaN, false), "invalid_input"],
    [() => CurveRegionJs.ellipse(1, Infinity, 4, false), "invalid_input"],
    [() => CurveRegionJs.star(2, 2, 1, false), "invalid_input"],
    [() => CurveRegionJs.star(4, 1, 2, false), "invalid_input"],
    [() => CurveRegionJs.teardrop(-1, 2, 4, false), "invalid_input"],
    [() => CurveRegionJs.egg(1, -1, 4, false), "invalid_input"],
    [() => CurveRegionJs.heart(1, 1, 7, false), "invalid_input"],
    [() => CurveRegionJs.star(0xffffffff, 2, 1, false), "resource_exhausted"],
    [() => CurveRegionJs.teardrop(1, 2, 0xffffffff, false), "resource_exhausted"],
    [() => CurveRegionJs.egg(1, 2, 0xffffffff, false), "resource_exhausted"],
    [() => CurveRegionJs.heart(1, 2, 0xffffffff, false), "resource_exhausted"],
    [() => CurveRegionJs.star(4, NaN, 1, false), "invalid_input"],
    [() => CurveRegionJs.teardrop(Infinity, 2, 4, false), "invalid_input"],
    [() => CurveRegionJs.egg(1, NaN, 4, false), "invalid_input"],
    [() => CurveRegionJs.heart(1, Infinity, 8, false), "invalid_input"],
  ]) {
    assert.throws(construct, (error) => error instanceof Error
      && error.name === "GeometryError" && error.code === code
      && error.message.length > 0);
  }
  for (const [profile, x, y] of [
    [takeCertifiedRegion(CurveRegionJs.star(4, 2, 1, false)), 0, 0],
    [takeCertifiedRegion(CurveRegionJs.teardrop(2, 3, 2, false)), 0, 1],
    [takeCertifiedRegion(CurveRegionJs.egg(2, 4, 4, false)), 0, 0],
    [takeCertifiedRegion(CurveRegionJs.heart(2, 2, 8, false)), 1, 1],
  ]) {
    const location = keep(profile.classifyXY(x, y, false));
    assert.equal(location.value, true);
    assert.equal(location.certainty, Certainty.Certified);
    const extrusion = keep(profile.extrude(3, false));
    assert.equal(extrusion.certainty, Certainty.Certified);
  }
  for (const approximate of [false, true]) {
    assert.throws(() => CurveRegionJs.ring(1, -1, 4, approximate), (error) =>
      error instanceof Error && error.code === "invalid_input");
    assert.throws(() => CurveRegionJs.crescent(1, 2, 0, 6, approximate), (error) =>
      error instanceof Error && error.code === "invalid_input");
  }
  // Permission to use the terminal does not imply it was consumed.
  for (const policy of [false, true]) {
    for (const construct of [
      () => CurveRegionJs.square(1, policy),
      () => CurveRegionJs.rectangle(2, 1, policy),
      () => CurveRegionJs.circle(1, 4, policy),
      () => CurveRegionJs.ellipse(1, 2, 4, policy),
      () => CurveRegionJs.rightTriangle(2, 1, policy),
      () => CurveRegionJs.regularNgon(4, 1, policy),
      () => CurveRegionJs.star(4, 2, 1, policy),
      () => CurveRegionJs.teardrop(2, 3, 2, policy),
      () => CurveRegionJs.egg(2, 4, 4, policy),
      () => CurveRegionJs.heart(2, 2, 8, policy),
    ]) {
      assert.equal(takeCertifiedRegion(construct()).isEmpty(), false);
    }
    assert.equal(takeCertifiedRegion(CurveRegionJs.circle(0, 4, policy)).isEmpty(), true);
  }
  const zeroSquare = takeCertifiedRegion(CurveRegionJs.square(0, false));
  const recoveredCurve = keep(zeroSquare.union(square, false));
  assert.equal(recoveredCurve.certainty, Certainty.Certified);
  // intoRegion consumes the wrapper; unregister it before transferring ownership.
  owned.pop();
  const recoveredRegion = keep(recoveredCurve.intoRegion());
  assert.equal(keep(recoveredRegion.classifyXY(0.5, 0.5, false)).value, true);
  assert.equal(keep(recoveredRegion.classifyXY(2, 0.5, false)).value, false);
  for (const approximate of [false, true]) {
    for (const [x, y, value, status] of [
      [0.5, 0.5, true, Status.Decided],
      [-1, 0.5, false, Status.Decided],
      [0, 0.5, undefined, Status.Boundary],
    ]) {
      const result = keep(square.classifyXY(x, y, approximate));
      assert.equal(result.status, status);
      assert.equal(result.value, value);
      assert.equal(result.certainty, Certainty.Certified);
      assert.equal(result.reason, undefined);
      assert.equal(result.approximate512Consumed, false);
    }
    const result = keep(empty.classifyXY(0, 0, approximate));
    assert.equal(result.status, Status.Decided);
    assert.equal(result.value, false);
    assert.equal(result.certainty, Certainty.Certified);
  }
  assert.equal(keep(empty.classifyXY(0, 0, false)).value, false);
  assert.equal(keep(square.classifyXY(0, 0.5, false)).status, Status.Boundary);
  assert.throws(() => square.classifyXY(NaN, 0, false));

  // Preserve the inverse-rotation boundary witness and independent inside/outside
  // points; the assertions observe the result, not the internal proof dispatch.
  const rotatedSquare = takeCertifiedRegion(square.rotate(13, false));
  const restoredSquare = takeCertifiedRegion(rotatedSquare.rotate(-13, false));
  assert.equal(keep(restoredSquare.classifyXY(0.5, 0, false)).status, Status.Boundary);
  for (const approximate of [false, true, false]) {
    for (const [x, y, value, status] of [
      [0.5, 0, undefined, Status.Boundary],
      [0.5, 0.5, true, Status.Decided],
      [2, 0.5, false, Status.Decided],
    ]) {
      const result = keep(restoredSquare.classifyXY(x, y, approximate));
      assert.equal(result.value, value);
      assert.equal(result.status, status);
      assert.equal(result.certainty, Certainty.Certified);
      assert.equal(result.approximate512Consumed, false);
      assert.equal(result.reason, undefined);
    }
  }
  // Check the nonzero-coordinate boundary of a whole-degree rotation/inverse.
  const exactBoundary = keep(restoredSquare.classifyXY(1, 0.5, false));
  assert.equal(exactBoundary.status, Status.Boundary);
  assert.equal(exactBoundary.certainty, Certainty.Certified);
  // Keep the binary64 13.1-degree rotation/inverse boundary witness too.
  // These assertions do not measure field degree, resource use or proof dispatch.
  const turnedSquare = takeCertifiedRegion(square.rotate(13.1, false));
  assert.equal(keep(takeCertifiedRegion(turnedSquare.rotate(-13.1, false)).classifyXY(1, 0.5, false)).status, Status.Boundary);
  // For the composite-angle fixture, require strict uncertainty before and after
  // a qualified terminal result. The binary64 sum here preserves the exact sum
  // of these two finite angle values; no toleranced geometric equality is asserted.
  const opaqueSquare = takeCertifiedRegion(takeCertifiedRegion(turnedSquare.rotate(0.5, false)).rotate(-(13.1 + 0.5), false));
  for (const approximate of [false, true, false]) {
    const result = keep(opaqueSquare.classifyXY(1, 0.5, approximate));
    assert.equal(result.value, undefined);
    assert.equal(result.status, approximate ? Status.Boundary : Status.Uncertain);
    assert.equal(result.certainty, approximate ? Certainty.Approximate512Consumed : undefined);
    assert.equal(result.approximate512Consumed, approximate);
    assert.equal(typeof result.reason, approximate ? "undefined" : "string");
  }

  const union = keep(square.union(square, false));
  assert.equal(union.certainty, Certainty.Certified);
  // The left-only, shared and right-only strips distinguish all four selections.
  for (const approximate of [false, true]) {
    const right = takeCertifiedRegion(square.translate(0.5, 0, approximate));
    for (const [operation, expected] of [
      ["union", [true, true, true]],
      ["intersection", [false, true, false]],
      ["difference", [true, false, false]],
      ["xor", [true, false, true]],
    ]) {
      const result = takeCertifiedRegion(square[operation](right, approximate));
      const actual = [0.25, 0.75, 1.25].map(x => {
        const point = keep(result.classifyXY(x, 0.5, approximate));
        assert.equal(point.status, Status.Decided);
        assert.equal(point.certainty, Certainty.Certified);
        return point.value;
      });
      assert.deepEqual(actual, expected, operation);
    }
  }
  const bounds = keep(square.boundingBox(false));
  assert.equal(bounds.certainty, Certainty.Certified);
  assert.equal(bounds.isEmpty, false);
  assert.equal(keep(bounds.min).x, 0);
  assert.equal(keep(bounds.max).x, 1);
  const emptyCurveBounds = keep(empty.boundingBox(false));
  assert.equal(emptyCurveBounds.isEmpty, true);
  assert.equal(emptyCurveBounds.min, undefined);
  assert.equal(emptyCurveBounds.max, undefined);
  assert.equal(emptyCurveBounds.certainty, Certainty.Certified);
  assert.equal(square.toRegionProfiles(false).certainty, Certainty.Certified);
  const arrays = square.toArrays(false);
  assert.equal(arrays.certainty, Certainty.Certified);
  assert.equal(arrays.indices.length, 6);

  // Revolution, sweep and twisted extrusion keep the native outcome category.
  // Sweep consumes its path points, so they are not registered in `owned`.
  /** Allocate point handles for immediate ownership transfer into a sweep call. */
  const sweepPath = (points) => points.map((xyz) => new Point3Js(...xyz));
  const ring = takeCertifiedRegion(CurveRegionJs.circle(0.08, 12, false));
  // R01: an unrelated component cannot change a signed authored meridian.
  const negativeMeridian = takeCertifiedRegion(square.translate(-2, 0, false));
  const positiveMeridian = takeCertifiedRegion(square.translate(1, 2, false));
  const signedProfiles = keep(negativeMeridian.union(positiveMeridian, false).intoRegion());
  const meridianWitness = keep(new Point3Js(-1.5, 0.5, 0));
  for (const approximate of [false, true, false]) {
    for (const segments of [3, 5, 6]) {
      for (const angle of [-720, 360, 1080]) {
        const result = signedProfiles.revolve(angle, segments, approximate);
        assert.equal(result.certainty, Certainty.Certified);
        const mesh = keep(result.intoMesh());
        const member = keep(mesh.containsPointWithContext(meridianWitness, false));
        assert.equal(member.certainty, Certainty.Certified);
        assert.equal(member.value, true);
      }
    }
    assert.throws(() => signedProfiles.revolve(450, 3, approximate), (error) =>
      error instanceof Error && error.name === "GeometryError" && error.code === "invalid_input");
  }
  // R20: keep the legacy swept boundary and request regularized material explicitly.
  const crossingRectangle = takeCertifiedRegion(CurveRegionJs.rectangle(5, 2, false));
  const crossingProfile = takeCertifiedRegion(crossingRectangle.translate(-2, 0, false));
  const solidWitness = keep(new Point3Js(1, 1, 0.5));
  for (const approximate of [false, true, false]) {
    for (const operation of ["revolve", "revolveSolid"]) {
      assert.throws(() => empty[operation](360, 0xffffffff, approximate),
        error => error instanceof Error && error.code === "resource_exhausted");
      const swept = empty[operation](-270, 3, approximate);
      assert.equal(swept.certainty, Certainty.Certified);
      assert.equal(keep(swept.intoMesh()).boundingBox(), undefined);
    }
    assert.throws(() => crossingProfile.revolve(270, 3, approximate));
    const result = crossingProfile.revolveSolid(270, 3, approximate);
    assert.equal(result.certainty, Certainty.Certified);
    const mesh = keep(result.intoMesh());
    const membership = keep(mesh.containsPointWithContext(solidWitness, false));
    assert.equal(membership.certainty, Certainty.Certified);
    assert.equal(membership.value, true);
    assert.throws(() => crossingProfile.revolveSolid(0, 3, approximate), (error) =>
      error instanceof Error && error.name === "GeometryError" && error.code === "invalid_input");
  }
  for (const approximate of [false, true]) {
    for (const [operation, code] of [
      [() => square.revolve(360, 1, approximate), "invalid_input"],
      [() => square.extrudeTwisted(0, 45, 1, 1, 4, approximate), "invalid_input"],
      [() => square.sweep(sweepPath([[0, 0, 0]]), approximate), "invalid_input"],
      // A chord that exactly reverses its predecessor has no slice normal.
      [() => square.sweep(sweepPath([[0, 0, 0], [0, 0, 1], [0, 0, -1]]), approximate),
        "invalid_input"],
    ]) {
      assert.throws(operation, (error) => error instanceof Error
        && error.name === "GeometryError" && error.code === code && error.message.length > 0);
    }
    // A non-planar sampled helix exercises frame transport and finite count
    // expectations. These assertions do not prove an embedded analytic tube.
    const helix = [];
    for (let index = 0; index < 8; index++) {
      const t = index * 0.15;
      helix.push([Math.cos(t) * 0.6, Math.sin(t) * 0.6, index * 0.04]);
    }
    const swept = keep(ring.sweep(sweepPath(helix), approximate));
    assert.equal(swept.certainty, Certainty.Certified);
    owned.pop();
    const tube = keep(swept.intoMesh());
    assert.equal(tube.vertexCount(), 8 * 12);
    assert.equal(tube.triangleCount(), 2 * 12 * 7 + 2 * 10);
  }

  // Derived native coordinates retain the unit width beyond binary64 spacing.
  // Display projection is separate; translate the solid back before inspecting it.
  const distantSquare = takeCertifiedRegion(square.translate(2 ** 53, 0, false));
  for (const approximate of [false, true]) {
    for (const height of [NaN, Infinity, -Infinity]) {
      assert.throws(() => distantSquare.extrude(height, approximate), (error) =>
        error instanceof Error && error.name === "GeometryError"
        && error.code === "invalid_input" && error.message.includes("finite"));
    }
    assert.throws(() => distantSquare.extrude(0, approximate), (error) =>
      error instanceof Error && error.name === "GeometryError"
      && error.code === "invalid_input" && error.message.includes("nonzero"));
    const extrusion = keep(distantSquare.extrude(2, approximate));
    assert.equal(extrusion.certainty, Certainty.Certified);
    owned.pop();
    const distantSolid = keep(extrusion.intoMesh());
    const restoredSolid = keep(distantSolid.translate(-(2 ** 53), 0, 0));
    const exactBounds = restoredSolid.boundingBox();
    assert.equal(keep(exactBounds.min).x, 0);
    const maximum = keep(exactBounds.max);
    assert.equal(maximum.x, 1);
    assert.equal(maximum.z, 2);
    assert.equal(distantSquare.toArrays(approximate).certainty, Certainty.Certified);
  }

  const cube = keep(MeshJs.cube(1));
  const crossing = keep(cube.translate(-0.5, 0, 0));
  const projective = keep(new Matrix4Js(0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0));
  for (const [operation, code] of [
    [() => cube.scale(0, 1, 1), "invalid_input"],
    [() => cube.scaleWithContext(0, 1, 1, true), "invalid_input"],
    [() => cube.translate(NaN, 0, 0), "invalid_input"],
    [() => cube.rotateWithContext(0, Infinity, 0, false), "invalid_input"],
    [() => cube.transform(projective), "unbounded"],
    [() => crossing.transform(projective), "unbounded"],
    [() => crossing.transformWithContext(projective, false), "unbounded"],
    [() => crossing.transformWithContext(projective, true), "unbounded"],
  ]) {
    assert.throws(operation, (error) => error instanceof Error
      && error.name === "GeometryError" && error.code === code
      && error.message.length > 0);
  }
  const finiteProjective = keep(keep(cube.translate(1, 0, 0)).transform(projective));
  assert.equal(finiteProjective.vertexCount(), 8);
  for (const [construct, code] of [
    [() => MeshJs.cube(NaN), "invalid_input"],
    [() => MeshJs.sphere(Infinity, 8, 4), "invalid_input"],
    [() => MeshJs.cube(-1), "invalid_input"],
    [() => MeshJs.cuboid(0, -1, 1), "invalid_input"],
    [() => MeshJs.sphere(0, 2, 4), "invalid_input"],
    [() => MeshJs.sphere(1, 0xffffffff, 2), "resource_exhausted"],
    [() => MeshJs.torus(1, 1, 8, 4), "unsupported"],
  ]) {
    assert.throws(construct, (error) => error instanceof Error
      && error.name === "GeometryError" && error.code === code
      && error.message.length > 0);
  }
  const zeroCube = keep(MeshJs.cube(0));
  assert.equal(zeroCube.vertexCount(), 0);
  assert.equal(zeroCube.triangleCount(), 0);
  assert.equal(keep(zeroCube.union(cube)).vertexCount() > 0, true);
  const inside = keep(new Point3Js(0.5, 0.5, 0.5));
  const member = keep(cube.containsPointWithContext(inside, false));
  assert.equal(member.status, Status.Decided);
  assert.equal(member.value, true);
  assert.equal(member.certainty, Certainty.Certified);
  const emptyMesh = keep(new MeshJs());
  assert.equal(emptyMesh.boundingBox(), undefined);
  const emptyBounds = keep(emptyMesh.boundingBoxWithContext(false));
  assert.equal(emptyBounds.isEmpty, true);
  assert.equal(emptyBounds.min, undefined);
  assert.equal(emptyBounds.max, undefined);
  assert.equal(emptyBounds.certainty, Certainty.Certified);
  const placedEmpty = keep(keep(emptyMesh.center()).floatOnZ());
  assert.equal(placedEmpty.vertexCount(), 0);
  assert.equal(keep(placedEmpty.union(cube)).containsPoint(inside), true);
  const origin = keep(MeshJs.fromArrays(new Float64Array([0, 0, 0]), new Uint32Array()));
  const originBounds = keep(origin.boundingBoxWithContext(false));
  assert.equal(originBounds.isEmpty, false);
  assert.equal(keep(originBounds.min).x, 0);
  assert.equal(keep(originBounds.max).x, 0);
  const positioned = keep(keep(cube.center()).floatOnZ());
  const positionedBounds = positioned.boundingBox();
  assert.equal(keep(positionedBounds.min).x, -0.5);
  assert.equal(keep(positionedBounds.max).z, 1);
  const openMesh = keep(MeshJs.fromArrays(
    new Float64Array([0, 0, 0, 1, 0, 0, 0, 1, 0]),
    new Uint32Array([0, 1, 2]),
  ));
  const separated = keep(cube.union(keep(cube.translate(4, 0, 0))));
  const gap = keep(new Point3Js(3, 1, 1));
  for (const approximate of [false, true]) {
    const result = separated.minkowskiSumWithContext(cube, approximate);
    assert.equal(result.certainty, Certainty.Certified);
    const sum = keep(result.intoMesh());
    assert.equal(sum.containsPoint(gap), false);
    assert.equal(keep(sum.union(emptyMesh)).containsPoint(gap), false);
    const hullResult = separated.minkowskiHullWithContext(cube, approximate);
    assert.equal(hullResult.certainty, Certainty.Certified);
    assert.equal(keep(hullResult.intoMesh()).containsPoint(gap), true);
    for (const invoke of [
      () => openMesh.minkowskiSumWithContext(emptyMesh, approximate),
      () => emptyMesh.minkowskiSumWithContext(openMesh, approximate),
      () => origin.minkowskiSumWithContext(cube, approximate),
    ]) {
      assert.throws(invoke, error => error instanceof Error && error.name === "GeometryError"
        && error.code === "invalid_input" && error.message.length > 0);
    }
    assert.throws(() => separated.minkowskiSumWithLimits(cube, approximate, 1, 100, 1000),
      error => error instanceof Error && error.code === "resource_exhausted");
    for (const source of [cube, emptyMesh]) {
      for (const invalidCount of [-1, -0.5, 1.5, NaN, Infinity, -Infinity, 4294967296, Number.MAX_VALUE]) {
        for (let slot = 0; slot < 3; slot++) {
          const limits = [1, 1, 64];
          limits[slot] = invalidCount;
          assert.throws(() => source.minkowskiSumWithLimits(source, approximate, ...limits),
            error => error instanceof Error && error.name === "GeometryError"
              && error.code === "invalid_input" && error.message.length > 0);
        }
      }
    }
    const zeroBudgetEmpty = emptyMesh.minkowskiSumWithLimits(emptyMesh, approximate, 0, 0, 0);
    assert.equal(zeroBudgetEmpty.certainty, Certainty.Certified);
    assert.equal(keep(zeroBudgetEmpty.intoMesh()).isEmpty(), true);
    assert.throws(() => cube.minkowskiSumWithLimits(cube, approximate, 0, 1, 64),
      error => error instanceof Error && error.code === "resource_exhausted");
    const upperBudget = cube.minkowskiSumWithLimits(cube, approximate, 4294967295, 4294967295, 4294967295);
    assert.equal(upperBudget.certainty, Certainty.Certified);
    assert.equal(keep(upperBudget.intoMesh()).containsPoint(inside), true);
    const recovered = separated.minkowskiSumWithLimits(cube, approximate, 64, 100, 1000);
    assert.equal(recovered.certainty, Certainty.Certified);
    assert.equal(keep(recovered.intoMesh()).containsPoint(gap), false);
  }
  assert.equal(keep(separated.minkowskiSum(cube)).containsPoint(gap), false);
  assert.equal(keep(separated.minkowskiHull(cube)).containsPoint(gap), true);
  assert.throws(() => openMesh.minkowskiSum(emptyMesh), error => error instanceof Error
    && error.code === "invalid_input");
  for (const approximate of [false, true]) {
    for (const operation of [
      "unionWithContext", "intersectionWithContext",
      "differenceWithContext", "xorWithContext",
    ]) {
      for (const emptyOnLeft of [false, true]) {
        const [left, right] = emptyOnLeft ? [emptyMesh, cube] : [cube, emptyMesh];
        const result = keep(left[operation](right, approximate));
        assert.equal(result.certainty, Certainty.Certified);
        owned.pop();
        const mesh = keep(result.intoMesh());
        const isEmpty = operation === "intersectionWithContext"
          || (operation === "differenceWithContext" && emptyOnLeft);
        assert.equal(mesh.containsPoint(inside), !isEmpty);
        if (isEmpty) {
          assert.equal(mesh.vertexCount(), 0);
          assert.equal(mesh.triangleCount(), 0);
          assert.equal(keep(mesh.union(cube)).containsPoint(inside), true);
        } else {
          assert.equal(keep(mesh.difference(cube)).isEmpty(), true);
        }
        const [invalidLeft, invalidRight] = emptyOnLeft
          ? [emptyMesh, openMesh] : [openMesh, emptyMesh];
        assert.throws(() => invalidLeft[operation](invalidRight, approximate),
          (error) => String(error).includes(
            `input mesh ${emptyOnLeft ? 1 : 0} has 3 boundary edges`));
      }
    }
  }
  assert.equal(keep(cube.boundingBoxWithContext(false)).certainty, Certainty.Certified);
  const rotatedCube = keep(cube.rotate(0, 0, 13));
  const restoredCube = keep(rotatedCube.rotate(0, 0, -13));
  const surfacePoint = keep(new Point3Js(0.5, 0, 0.5));
  for (const approximate of [false, true, false]) {
    const result = keep(restoredCube.containsPointWithContext(surfacePoint, approximate));
    // The certified lower supporting plane proves non-interiority of this
    // retained mesh, without proving fidelity of the inverse rotation.
    assert.equal(result.status, Status.Decided);
    assert.equal(result.value, false);
    assert.equal(result.certainty, Certainty.Certified);
    assert.equal(result.reason, undefined);
  }
  // Retain the upper-coordinate surface witness as a separate strict query.
  const unresolvedSurfacePoint = keep(new Point3Js(1, 0.5, 0.5));
  const exactSurface = keep(restoredCube.containsPointWithContext(unresolvedSurfacePoint, false));
  assert.equal(exactSurface.status, Status.Decided);
  assert.equal(exactSurface.value, false);
  assert.equal(exactSurface.certainty, Certainty.Certified);
  // Check the binary64 13.1-degree inverse pair without asserting which proof
  // method the native predicate uses or what algebraic resources it consumes.
  const turnedCube = keep(cube.rotate(0, 0, 13.1));
  const inverseCube = keep(turnedCube.rotate(0, 0, -13.1));
  const inverseSurface = keep(inverseCube.containsPointWithContext(unresolvedSurfacePoint, false));
  assert.equal(inverseSurface.status, Status.Decided);
  assert.equal(inverseSurface.value, false);
  assert.equal(inverseSurface.certainty, Certainty.Certified);
  // The composite-angle fixture must retain strict Unknown and expose qualified
  // approximate noncontainment; warming must not create a strict certificate.
  const opaqueCube = keep(keep(turnedCube.rotate(0, 0, 0.5)).rotate(0, 0, -(13.1 + 0.5)));
  for (const approximate of [false, true, false]) {
    const result = keep(opaqueCube.containsPointWithContext(unresolvedSurfacePoint, approximate));
    assert.equal(result.status, approximate ? Status.Decided : Status.Unknown);
    assert.equal(result.value, approximate ? false : undefined);
    assert.equal(result.certainty, approximate ? Certainty.Approximate512Consumed : undefined);
    assert.equal(typeof result.reason, approximate ? "undefined" : "string");
  }
  assert.throws(() => MeshJs.fromArrays(new Float64Array([0, 1]), new Uint32Array()));
  assert.throws(() => MeshJs.fromArrays(new Float64Array([0, 0, 0]), new Uint32Array([0, 0])));
  assert.throws(() => MeshJs.fromArrays(new Float64Array([Infinity, 0, 0]), new Uint32Array()));
  assert.throws(() => MeshJs.fromArrays(new Float64Array([0, 0, 0]), new Uint32Array([0, 1, 2])));

  const body = keep(MeshJs.cuboid(12, 12, 4));
  const cylinder = keep(MeshJs.cylinder(2, 6, 16));
  const drill = keep(cylinder.translate(6, 6, -1));
  for (const approximate of [false, true]) {
    const difference = keep(body.differenceWithContext(drill, approximate));
    assert.equal(difference.certainty, Certainty.Certified);
    assert.equal(difference.approximate512Consumed, false);
    // intoMesh consumes its result wrapper, so release that wrapper from owned.
    owned.pop();
    const mesh = keep(difference.intoMesh());
    // Block and hole corners only: two 20-vertex faces with one hole, four
    // sides and sixteen walls.
    assert.equal(mesh.triangleCount(), 80);
    for (const [x, y, z, expected] of [
      [1, 1, 2, true], [6, 6, 2, false], [-1, 6, 2, false],
    ]) {
      const point = keep(new Point3Js(x, y, z));
      const membership = keep(mesh.containsPointWithContext(point, false));
      assert.equal(membership.status, Status.Decided);
      assert.equal(membership.certainty, Certainty.Certified);
      assert.equal(membership.value, expected);
    }
  }

  const planeResult = keep(PlaneJs.FromComponentsWithContext(0, 0, 0, 1, 0, 0, 0, 1, 0, false));
  assert.equal(planeResult.certainty, Certainty.Certified);
  owned.pop();
  const plane = keep(planeResult.intoPlane());
  assert.equal(keep(plane.reflectionMatrixWithContext(false)).certainty, Certainty.Certified);
  const zeroVector = keep(new Vector3Js(0, 0, 0));
  const direction = keep(new Vector3Js(1, 2, 3));
  assert.equal(zeroVector.length(), 0);
  assert.equal(keep(new Vector3Js(3, 4, 12)).length(), 13);
  const huge = keep(new Vector3Js(Number.MAX_VALUE, Number.MAX_VALUE, 0));
  assert.ok(Number.isNaN(huge.length()));
  assert.ok(Number.isFinite(keep(huge.scale(0.5)).length()));
  // Inverse rotations cancel mathematically, but the resulting trigonometric
  // residual has no sign certificate at the scalar square root's current limit.
  const xAxis = keep(new Vector3Js(1, 0, 0));
  const zAxis = keep(new Vector3Js(0, 0, 1));
  assert.throws(() => xAxis.rotate(zeroVector, 1), error =>
    error instanceof Error && error.name === "GeometryError" && error.code === "invalid_input");
  const rotated = keep(xAxis.rotate(zAxis, 1));
  const residual = keep(keep(rotated.rotate(zAxis, -1)).subtract(xAxis));
  assert.throws(() => residual.length(), error =>
    error instanceof Error && error.name === "GeometryError"
      && error.code === "resource_exhausted" && error.message.length > 0);
  assert.equal(xAxis.length(), 1);
  assert.equal(direction.angle(direction), 0);
  assert.equal(direction.angle(keep(new Vector3Js(-1, -2, -3))), Math.PI);
  assert.throws(() => zeroVector.angle(zeroVector), error =>
    error instanceof Error && error.name === "GeometryError"
      && error.code === "invalid_input" && error.message.length > 0);
  console.log("WASM certainty, query status, geometry, and invalid-input checks passed");
} finally {
  for (const value of owned.reverse()) value.free();
}
