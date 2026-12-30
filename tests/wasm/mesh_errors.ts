// TypeScript consumer of categorized modeling errors and consuming empty-mesh
// outcomes. Diagnostics must remain readable after native inputs are freed.
import { CurveRegionJs, MeshJs, GeometryCertaintyJs, PlaneJs, Vector3Js } from "./csgrs";
import type { GeometryValidationError } from "./csgrs";

/** Throw on a failed witness and narrow the checked condition for TypeScript. */
function check(condition: boolean, message: string): asserts condition {
  if (!condition) throw new Error(message);
}
/** Retain the expected host error and its typed view after native input cleanup. */
function capture(operation: () => unknown, expected: GeometryValidationError["code"] = "invalid_input"): GeometryValidationError {
  let value: unknown;
  try { value = operation(); }
  catch (error: unknown) {
    check(error instanceof Error, "native failure must be a host Error");
    check(error.name === "GeometryError" && "code" in error, "typed native category missing");
    const typed = error as GeometryValidationError;
    const category: GeometryValidationError["code"] = typed.code;
    check(category === expected, "incorrect native category");
    check(typed.message.length > 0, "native diagnostic missing");
    return typed;
  }
  if (typeof value === "object" && value !== null && "free" in value && typeof value.free === "function") value.free();
  throw new Error("failed operation returned a successful value");
}
const empty = new MeshJs();
const bad = MeshJs.fromArrays(Float64Array.from([0,0,0,1,0,0,0,1,0]),Uint32Array.from([0,1,2]));
let diagnostic: GeometryValidationError;
try {
  diagnostic = capture(() => bad.union(empty));
  capture(() => empty.intersectionWithContext(bad,false));
  capture(() => bad.convexHullWithContext(true));
  capture(() => empty.subdivide(0));
  capture(() => empty.subdivide(2 ** 32 + 1));
  capture(() => MeshJs.cylinder(1, 1, 3.5));
  capture(() => CurveRegionJs.circle(1, 3.5, false));
  const result = empty.unionWithContext(empty,false);
  check(result.certainty === GeometryCertaintyJs.Certified,"empty composition lost certainty");
  const mesh = result.intoMesh();
  try {
    const imported = MeshJs.fromSTL(mesh.toSTLBinary());
    try { check(imported.isEmpty(),"empty STL round trip changed geometry"); }
    finally { imported.free(); }
  } finally { mesh.free(); }
} finally { bad.free(); empty.free(); }
check(diagnostic.name === "GeometryError" && diagnostic.message.length > 0,"diagnostic died with native handles");

const x = new Vector3Js(1, 0, 0), z = new Vector3Js(0, 0, 1);
const first = x.rotate(z, 1), composed = first.rotate(z, 2), direct = x.rotate(z, 3);
const difference = composed.subtract(direct), residual = difference.cross(x);
const tiny = z.scale(2 ** -1024), normal = residual.add(tiny);
let terminal: GeometryValidationError;
try {
  capture(() => PlaneJs.FromNormalComponents(0, 0, 0, 0));
  const strict = capture(() => PlaneJs.FromNormal(normal, 0), "undecided");
  check(strict.approximate512Consumed === undefined, "strict refusal claimed terminal use");
  terminal = capture(() => PlaneJs.FromNormalWithContext(normal, 0, true), "undecided");
} finally {
  for (const handle of [normal, tiny, residual, difference, direct, composed, first, z, x]) handle.free();
}
check(terminal.approximate512Consumed === true, "terminal refusal lost its receipt");
