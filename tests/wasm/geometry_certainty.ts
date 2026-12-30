// The runner copies this beside the generated csgrs.d.ts before type-checking.
// Exercises declared query/status/receipt types and consuming ownership methods.
// The runtime checks are selected fixture observations, not a complete geometry proof.
import {
  CurveRegionJs, CurveRegionResultJs, GeometryBoolResultJs, GeometryCertaintyJs,
  GeometryQueryStatusJs, Matrix4Js, MeshJs, Point3Js,
} from "./csgrs";

/** Former entry points must stay absent from generated declarations. */
type MissingMethod<T extends never> = T;
type RemovedQueries = MissingMethod<Extract<keyof CurveRegionJs, "containsXY" | "containsXYWithContext" |
  "transformWithContext" | "translateWithContext" | "scaleWithContext" |
  "rotateWithContext" | "boundingBoxWithContext">>;

/** Enforce exhaustive status handling at compile time and fail on an unexpected runtime value. */
function assertNever(value: never): never {
  throw new Error(`Unexpected query status: ${value}`);
}

/** Format each query state while preserving the optional value/receipt/reason types. */
function describe(query: GeometryBoolResultJs): string {
  const certainty: GeometryCertaintyJs | undefined = query.certainty;
  const reason: string | undefined = query.reason;
  const value: boolean | undefined = query.value;
  const status = query.status;
  switch (status) {
    case GeometryQueryStatusJs.Decided:
      return `${value} (${certainty})`;
    case GeometryQueryStatusJs.Boundary:
      return `boundary (${certainty})`;
    case GeometryQueryStatusJs.Uncertain:
    case GeometryQueryStatusJs.Unknown:
      return `unresolved: ${reason}`;
    default:
      return assertNever(status);
  }
}

/** Consume a certified constructor result and transfer its region to the caller. */
function takeCertifiedRegion(outcome: CurveRegionResultJs): CurveRegionJs {
  if (outcome.certainty !== GeometryCertaintyJs.Certified) {
    outcome.free();
    throw new Error("Uncertified profile");
  }
  return outcome.intoRegion();
}

const square = takeCertifiedRegion(CurveRegionJs.square(1, false));
const query = square.classifyXY(0, 0.5, false);
describe(query);
query.free();
square.free();

for (const profile of [
  takeCertifiedRegion(CurveRegionJs.star(4, 2, 1, false)),
  takeCertifiedRegion(CurveRegionJs.teardrop(2, 3, 2, false)),
  takeCertifiedRegion(CurveRegionJs.egg(2, 4, 4, false)),
  takeCertifiedRegion(CurveRegionJs.heart(2, 2, 8, false)),
]) {
  const extrusion = profile.extrude(3, false);
  const receipt: GeometryCertaintyJs = extrusion.certainty;
  if (receipt !== GeometryCertaintyJs.Certified) throw new Error("Uncertified fixture");
  extrusion.free();
  profile.free();
}

const planarSource = takeCertifiedRegion(CurveRegionJs.square(1, false));
const normalizedMatrix = new Matrix4Js(4, 0, 17, 2, 0, -6, 19, 4, 0, 0, 0, 0, 0, 0, 23, 2);
const transformed: CurveRegionResultJs = planarSource.transform(normalizedMatrix, false);
const transformReceipt: GeometryCertaintyJs = transformed.certainty;
if (transformReceipt !== GeometryCertaintyJs.Certified) throw new Error("Uncertified transform");
const planarImage = transformed.intoRegion();
const imageQuery: GeometryBoolResultJs = planarImage.classifyXY(2, 0, false);
const classified: boolean | undefined = imageQuery.value;
imageQuery.free();
if (classified !== true) throw new Error("Wrong homogeneous image");
planarImage.free();
normalizedMatrix.free();
planarSource.free();

const cube = MeshJs.cube(1);
const bounds = cube.boundingBoxWithContext(false);
const minimum: Point3Js | undefined = bounds.min;
const maximum: Point3Js | undefined = bounds.max;
const empty: boolean = bounds.isEmpty;
if (!empty && minimum && maximum) {
  minimum.free();
  maximum.free();
}
bounds.free();
const result = cube.unionWithContext(cube, false);
const certainty: GeometryCertaintyJs = result.certainty;
if (certainty === GeometryCertaintyJs.Certified) {
  const mesh = result.intoMesh(); // Consumes the result wrapper.
  mesh.free();
} else {
  result.free();
}
const sumResult = cube.minkowskiSumWithLimits(cube, false, 1, 1, 64);
const sumCertainty: GeometryCertaintyJs = sumResult.certainty;
if (sumCertainty !== GeometryCertaintyJs.Certified) throw new Error("Uncertified sum");
const sum = sumResult.intoMesh();
sum.free();
const hullResult = cube.minkowskiHullWithContext(cube, false);
hullResult.intoMesh().free();
cube.minkowskiHull(cube).free();
cube.free();

const solidRectangle = takeCertifiedRegion(CurveRegionJs.rectangle(5, 2, false));
const translated = solidRectangle.translate(-2, 0, false);
if (translated.certainty !== GeometryCertaintyJs.Certified) throw new Error("Uncertified translation");
const solidProfile = translated.intoRegion();
const solidResult = solidProfile.revolveSolid(270, 3, false);
const solidReceipt: GeometryCertaintyJs = solidResult.certainty;
if (solidReceipt !== GeometryCertaintyJs.Certified) throw new Error("Uncertified revolution");
const revolvedSolid: MeshJs = solidResult.intoMesh();
revolvedSolid.free();
solidProfile.free();
solidRectangle.free();
