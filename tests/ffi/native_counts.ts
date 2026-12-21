// Observe logical arguments and failure ordering at the consumer-supplied loader.
import { CurveRegion, TriangleMesh, loadCsgrs } from "../../bindings/js/csgrs";

/** Fail without weakening the check when Node assertions are unavailable. */
function check(ok: boolean, message: string): void {
  if (!ok) throw new Error(message);
}

const calls: unknown[][] = [];
/** Record the exact arguments and provide distinct opaque stand-ins for owned handles. */
function call<T>(name: string, ...args: unknown[]): T {
  calls.push([name, ...args]);
  return {} as T;
}

/** Verify that invalid sizes never reach a loader, even for empty geometry. */
function invalid(field: string, construct: () => unknown): void {
  const before = calls.length;
  try {
    construct();
  } catch (error) {
    check(error instanceof RangeError && error.message.includes(field), "missing " + field);
    check((error as { status?: number }).status === 4, "missing validation category");
    check(calls.length === before, "invalid input reached the loader");
    return;
  }
  throw new Error("accepted invalid " + field);
}

const narrow = { sizeTBits: 32 as const, call };
loadCsgrs(narrow);
const empty = CurveRegion.square("f64", 0);
const points: [number, number, number][] = [[0, 0, 0], [1, 0, 0], [0, 1, 0]];
try {
  for (const bad of [3.5, 3 - 2 ** 32, 2 ** 32 + 3, -1, NaN, Infinity, -Infinity]) {
    invalid("segments", () => TriangleMesh.sphere("f64", 0, bad, 2));
    invalid("stacks", () => TriangleMesh.sphere("f64", 1, 3, bad));
    invalid("segments", () => TriangleMesh.cylinder("f32", 1, -1, bad));
    invalid("segments", () => CurveRegion.circle("i128", 1n, bad));
    invalid("segments", () => empty.revolve(90, bad));
  }
  for (const bad of [2 ** 32, -1, 0.5, NaN]) {
    invalid("face index", () => TriangleMesh.polyhedron("f64", points, [[bad, 1, 2]]));
  }
  const sparse = [0, 1, 2];
  delete sparse[1];
  invalid("face index", () => TriangleMesh.polyhedron("f64", points, [sparse]));
  const face = TriangleMesh.polyhedron("f64", points, [[0, 1, 2], [2, 1, 0]]);
  check(JSON.stringify(calls[calls.length - 1].slice(2)) === "[[0,1,2,2,1,0],[0,3,6]]",
        "flattened face ranges changed");
  face.free();
  const result = empty.revolve(90, 0xffffffff);
  check(calls[calls.length - 1][3] === 0xffffffff, "max 32-bit count changed");
  result.free();
} finally {
  empty.free();
}

// Do not impose the WebAssembly width on a native 64-bit consumer.
const wide = { sizeTBits: 64 as const, call };
for (const loader of [wide, { call }]) {
  loadCsgrs(loader);
  invalid("segments", () => CurveRegion.circle("f64", 1, 2 ** 64));
  const result = CurveRegion.circle("f64", 0, 2 ** 32 + 3);
  check(calls[calls.length - 1][2] === 2 ** 32 + 3, "64-bit count changed");
  result.free();
}
