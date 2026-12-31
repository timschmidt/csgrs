// Compile and execute beside the actual generated csgrs.js and csgrs.d.ts.
// Covers discriminated format-error fields, owned outcomes and selected native
// STL continuation. The twelve-triangle count alone does not certify the intended set.
import { CurveRegionJs, Point3Js, MeshJs, GeometryCertaintyJs, GeometryMeshResultJs } from "./csgrs";
import type { MeshDisplayArrays, RegionDisplayArrays, RegionProfileInput, RegionProfilesResult, GeometryIoError, GeometryValidationError } from "./csgrs";

/** Require exhaustive discriminant handling at compile time and reject unexpected runtime variants. */
function unreachable(value: never): never {
  throw new Error(`Unexpected IO variant: ${value}`);
}

/** Read each variant's declared fields after narrowing by code, including optional OS codes and causes. */
function describe(error: GeometryIoError): string {
  const format: string = error.format;
  switch (error.code) {
    case "std_io": {
      const kind: string = error.ioKind;
      const osCode: number | undefined = error.osCode;
      const cause: Error = error.cause;
      return `${format}: ${kind} (${osCode}): ${cause.message}`;
    }
    case "parse_float":
    case "dxf":
    case "gerber_codegen": {
      const cause: Error = error.cause;
      return `${format}: ${cause.message}`;
    }
    case "malformed_input":
    case "unsupported":
    case "geometry":
    case "gerber_parsing": {
      const detail: string = error.detail;
      return `${format}: ${detail}`;
    }
    case "unrepresentable_coordinate": {
      const field: string = error.field;
      const target: string = error.target;
      return `${format}: ${field} cannot use ${target}`;
    }
    case "invalid_metadata": {
      const field: string = error.field;
      return `${format}: invalid ${field}`;
    }
    case "size_overflow": {
      const limit: string = error.limit;
      return `${format}: ${limit}`;
    }
    case "construction": {
      const cause: GeometryValidationError = error.cause;
      const line: number | undefined = error.line;
      const location = line === undefined ? format : `${format} line ${line}`;
      return `${location}: ${cause.code}: ${cause.message}`;
    }
    default:
      return unreachable(error);
  }
}

/** Fail a witness and narrow its condition for subsequent typed field access. */
function ensure(value: boolean, message: string): asserts value {
  if (!value) throw new Error(message);
}

/** Capture documented format-entry failures, checking host identity before using the declared IO union. */
// The cast relies on the called boundary's contract; it is not a full runtime schema validator.
function caughtIo(operation: () => unknown): GeometryIoError {
  let value: unknown;
  try { value = operation(); }
  catch (error: unknown) {
    ensure(error instanceof Error && error.name === "GeometryIoError", "typed format failure required");
    // This catch handles only documented CSGRS format entry points. The runtime
    // JS matrix independently verifies their discriminants and variant fields.
    const typed = error as GeometryIoError;
    ensure(describe(typed).length > 0, "diagnostic must survive");
    return typed;
  }
  if (value instanceof MeshJs) value.free();
  throw new Error("invalid format operation returned a model");
}

const owned: Array<{ free(): void }> = [];
/** Register a native handle while preserving its concrete TypeScript type. */
function keep<T extends { free(): void }>(value: T): T {
  owned.push(value);
  return value;
}
/** Consume a registered mesh outcome and transfer cleanup responsibility to its returned mesh. */
function takeMesh(result: GeometryMeshResultJs): MeshJs {
  const index = owned.indexOf(result);
  ensure(index >= 0, "owned result required");
  owned.splice(index, 1);
  return keep(result.intoMesh());
}

try {
  const source = keep(MeshJs.cube(0.25));
  const bytes: Uint8Array = source.toSTLBinary();
  const restored: MeshJs = keep(MeshJs.fromSTL(bytes));
  const empty = keep(new MeshJs());
  const outcome = keep(restored.unionWithContext(empty, false));
  const certainty: GeometryCertaintyJs = outcome.certainty;
  ensure(certainty === GeometryCertaintyJs.Certified, "parsed geometry must certify independently");
  const mesh = takeMesh(outcome);
  ensure(mesh.triangleCount() === 12, "complete imported cube required");
  const invalid = caughtIo(() => MeshJs.fromSTL(new TextEncoder().encode("not an STL")));
  ensure(invalid.code === "std_io" && invalid.format === "STL", "parser category must survive");
  ensure(invalid.cause instanceof Error, "parser cause required");
  const open = keep(MeshJs.fromArrays(
    Float64Array.from([0, 0, 0, 1, 0, 0, 0, 1, 0]), Uint32Array.from([0, 1, 2]),
  ));
  const topology = caughtIo(() => MeshJs.fromSTL(open.toSTLBinary()));
  ensure(topology.code === "construction", "native validation failure required");
  ensure(topology.line === undefined, "binary STL has no source line");
  const cause: GeometryValidationError = topology.cause;
  ensure(cause.code === "invalid_input", "native category must survive");
  console.log("TypeScript native STL pipeline and discriminated errors passed");
} finally {
  for (const value of owned.reverse()) value.free();
}

/** Replay an asymmetric hole from one-shot iterables and sweep the result. */
function checkProfiles(): void {
  for (const policy of [false, true]) {
    const material = [[0, 0], [4, 0], [4, 4], [0, 4], [0, 0]];
    const hole = [[1, 1], [1, 2], [2, 2], [2, 1], [1, 1]];
    const profile: RegionProfileInput = {
      material: material.map(p => new Float64Array(p)).values(),
      holes: new Set([hole]),
    };
    const source = CurveRegionJs.fromRegionProfiles([profile].values(), policy);
    if (source.certainty !== GeometryCertaintyJs.Certified) throw new Error("profile import");
    const region = source.intoRegion();
    try {
      const exported: RegionProfilesResult = region.toRegionProfiles(policy);
      if (exported.certainty !== GeometryCertaintyJs.Certified ||
          exported.approximate512Consumed || exported.profiles.length !== 1 ||
          exported.profiles[0].holes.length !== 1) throw new Error("profile export");
      if (JSON.stringify(exported.profiles[0].material) !== JSON.stringify(material) ||
          JSON.stringify(exported.profiles[0].holes[0]) !== JSON.stringify(hole)) {
        throw new Error("projected XY traversal changed");
      }
      const replay = CurveRegionJs.fromRegionProfiles(exported.profiles, policy);
      if (replay.certainty !== GeometryCertaintyJs.Certified) throw new Error("profile reimport");
      const restored = replay.intoRegion();
      try {
        for (const [x, y, expected] of [[3, 3, true], [1.5, 1.5, false], [5, 1, false]] as const) {
          const query = restored.classifyXY(x, y, policy);
          try {
            if (query.certainty !== GeometryCertaintyJs.Certified || query.value !== expected) {
              throw new Error("profile membership changed");
            }
          } finally { query.free(); }
        }
        const planar: RegionDisplayArrays = restored.toArrays(policy);
        ensure(planar.certainty === GeometryCertaintyJs.Certified && !planar.approximate512Consumed,
          "planar triangulation receipt");
        ensure(planar.indices.length === 24 && planar.positions.length === 24 &&
          planar.positions.every((z, i) => i % 3 !== 2 || z === 0) &&
          planar.normals.length === planar.positions.length &&
          planar.normals.every((v, i) => v === (i % 3 === 2 ? 1 : 0)), "planar display rows");
        const flat = MeshJs.fromArrays(planar.positions, planar.indices);
        try {
          const display: MeshDisplayArrays = flat.toArrays();
          ensure(display.positions.every((v, i) => v === planar.positions[i]) &&
            display.indices.every((v, i) => v === planar.indices[i]) &&
            display.normals.every((v, i) => v === planar.normals[i]), "flat replay");
        } finally { flat.free(); }
        const path = [new Point3Js(0, 0, 0), new Point3Js(0, 0, 2)];
        const swept = restored.sweep(path, policy);
        if (swept.certainty !== GeometryCertaintyJs.Certified) throw new Error("sweep");
        const mesh = swept.intoMesh();
        try {
          if (mesh.vertexCount() !== 16 || mesh.triangleCount() !== 32) throw new Error("walls");
        } finally { mesh.free(); }
      } finally { restored.free(); }
    } finally { region.free(); }
  }
}
checkProfiles();
